// YOLO on the RDK X5's BPU through D-Robotics' libdnn (hb_dnn.h).
#include <stdexcept>

#include "parallax_car/detector.hpp"

#ifdef PARALLAX_WITH_BPU
#include <algorithm>
#include <array>
#include <cstring>

#include "dnn/hb_dnn.h"
#include "dnn/hb_sys.h"
#include "parallax_car/perception.hpp"

namespace parallax {
namespace {

void check(int32_t code, const char* what) {
  if (code != 0) throw std::runtime_error(std::string("libdnn: ") + what + " failed with code " + std::to_string(code));
}

// A cached BPU memory block, freed with the object.
class Memory {
 public:
  Memory() = default;
  Memory(const Memory&) = delete;
  Memory& operator=(const Memory&) = delete;
  ~Memory() {
    if (mem_.virAddr) hbSysFreeMem(&mem_);
  }
  void allocate(uint32_t size) { check(hbSysAllocCachedMem(&mem_, size), "allocate memory"); }
  const hbSysMem& get() const { return mem_; }

 private:
  hbSysMem mem_{};
};

class BpuDetector : public Detector {
 public:
  BpuDetector(const std::string& path, float score, float light_score, double nms_iou)
      : score_(score), light_score_(light_score), nms_iou_(nms_iou) {
    const char* file = path.c_str();
    check(hbDNNInitializeFromFiles(&packed_, &file, 1), "load model");
    const char** names = nullptr;
    int count = 0;
    check(hbDNNGetModelNameList(&names, &count, packed_), "list models");
    name_ = names[0];
    check(hbDNNGetModelHandle(&model_, packed_, names[0]), "open model");

    check(hbDNNGetInputTensorProperties(&input_.properties, model_, 0), "read input");
    if (input_.properties.tensorType != HB_DNN_IMG_TYPE_NV12) throw std::runtime_error("model input is not NV12");
    in_h_ = input_.properties.validShape.dimensionSize[2];
    in_w_ = input_.properties.validShape.dimensionSize[3];
    stride_ = std::max(in_w_, input_.properties.alignedShape.dimensionSize[3]);
    input_.properties.alignedShape = input_.properties.validShape;
    input_.properties.alignedShape.dimensionSize[3] = stride_;
    input_memory_.allocate(static_cast<uint32_t>(stride_) * in_h_ * 3 / 2);
    input_.sysMem[0] = input_memory_.get();

    int32_t outputs = 0;
    check(hbDNNGetOutputCount(&outputs, model_), "count outputs");
    if (outputs != 6) throw std::runtime_error("expected a YOLO model with 6 outputs");
    for (int i = 0; i < 6; ++i) {
      check(hbDNNGetOutputTensorProperties(&output_[i].properties, model_, i), "read output");
      output_memory_[i].allocate(output_[i].properties.alignedByteSize);
      output_[i].sysMem[0] = output_memory_[i].get();
    }
    // pair class (80) and box (64) heads by grid size: their order differs between model builds
    const int strides[3] = {8, 16, 32};
    for (int level = 0; level < 3; ++level) {
      heads_[level] = {find_output(in_h_ / strides[level], 80), find_output(in_h_ / strides[level], 64),
                       strides[level]};
    }
  }

  ~BpuDetector() override {
    if (packed_) hbDNNRelease(packed_);
  }

  std::vector<RawBox> detect(const cv::Mat& y, const cv::Mat& uv) override {
    letterbox_nv12(y, uv, in_h_, in_w_, letterbox_);
    auto* dst = static_cast<uint8_t*>(input_.sysMem[0].virAddr);
    for (int r = 0; r < letterbox_.rows; ++r)
      std::memcpy(dst + static_cast<size_t>(r) * stride_, letterbox_.ptr(r), in_w_);
    check(hbSysFlushMem(&input_.sysMem[0], HB_SYS_MEM_CACHE_CLEAN), "flush input");

    hbDNNTaskHandle_t task = nullptr;
    hbDNNTensor* outputs = output_.data();
    hbDNNInferCtrlParam control;
    HB_DNN_INITIALIZE_INFER_CTRL_PARAM(&control);
    check(hbDNNInfer(&task, &outputs, &input_, model_, &control), "start inference");
    const int32_t done = hbDNNWaitTaskDone(task, 0);
    hbDNNReleaseTask(task);
    check(done, "inference");
    for (auto& out : output_) check(hbSysFlushMem(&out.sysMem[0], HB_SYS_MEM_CACHE_INVALIDATE), "read result");

    std::vector<RawBox> found;
    for (const Head& head : heads_) {
      const int grid_h = in_h_ / head.stride, grid_w = in_w_ / head.stride;
      unpack(output_[head.cls], grid_h * grid_w, grid_w, 80, cls_);
      unpack(output_[head.box], grid_h * grid_w, grid_w, 64, box_);
      decode_level(cls_.data(), box_.data(), grid_h * grid_w, grid_w, 80, head.stride, std::min(score_, light_score_),
                   found);
    }
    found.erase(std::remove_if(found.begin(), found.end(),
                               [&](const RawBox& box) { return !wanted(box, score_, light_score_); }),
                found.end());
    std::vector<RawBox> kept = nms(found, nms_iou_);
    scale_boxes_back(kept, y.cols, y.rows, in_w_, in_h_);
    return kept;
  }

  std::string name() const override { return name_; }

 private:
  struct Head {
    int cls, box, stride;
  };

  int find_output(int grid_h, int channels) const {
    for (int i = 0; i < 6; ++i) {
      const auto& shape = output_[i].properties.validShape;
      if (shape.dimensionSize[1] == grid_h && shape.dimensionSize[3] == channels) return i;
    }
    throw std::runtime_error("model has no output of the expected shape");
  }

  // One NHWC output into plain floats: skips alignment padding and applies the per-channel scale of int32 outputs.
  static void unpack(const hbDNNTensor& tensor, int cells, int grid_w, int channels, std::vector<float>& out) {
    const hbDNNTensorProperties& p = tensor.properties;
    const int aligned_w = p.alignedShape.dimensionSize[2], aligned_c = p.alignedShape.dimensionSize[3];
    const bool scaled = p.quantiType == SCALE;
    if (!scaled && p.tensorType != HB_DNN_TENSOR_TYPE_F32) throw std::runtime_error("unsupported output type");
    if (scaled && p.tensorType != HB_DNN_TENSOR_TYPE_S32) throw std::runtime_error("unsupported quantised type");
    out.resize(static_cast<size_t>(cells) * channels);
    for (int i = 0; i < cells; ++i) {
      const size_t at = (static_cast<size_t>(i / grid_w) * aligned_w + i % grid_w) * aligned_c;
      float* dst = out.data() + static_cast<size_t>(i) * channels;
      if (!scaled) {
        std::memcpy(dst, static_cast<const float*>(tensor.sysMem[0].virAddr) + at, channels * sizeof(float));
        continue;
      }
      const int32_t* src = static_cast<const int32_t*>(tensor.sysMem[0].virAddr) + at;
      for (int c = 0; c < channels; ++c)
        dst[c] = static_cast<float>(src[c]) * p.scale.scaleData[p.scale.scaleLen == 1 ? 0 : c];
    }
  }

  float score_, light_score_;
  double nms_iou_;
  hbPackedDNNHandle_t packed_ = nullptr;
  hbDNNHandle_t model_ = nullptr;
  std::string name_;
  int in_h_ = 0, in_w_ = 0, stride_ = 0;
  Memory input_memory_;
  std::array<Memory, 6> output_memory_;
  hbDNNTensor input_{};
  std::array<hbDNNTensor, 6> output_{};
  std::array<Head, 3> heads_{};
  cv::Mat letterbox_;
  std::vector<float> cls_, box_;
};

// The lane-line model: one NV12 input; an output named "lines" of two float score planes (not a line, a line). Ours has
// only that one; TwinLiteNet also gives "drivable".
class BpuLaneSegmenter : public LaneSegmenter {
 public:
  explicit BpuLaneSegmenter(const std::string& path) {
    const char* file = path.c_str();
    check(hbDNNInitializeFromFiles(&packed_, &file, 1), "load lane model");
    const char** names = nullptr;
    int count = 0;
    check(hbDNNGetModelNameList(&names, &count, packed_), "list models");
    name_ = names[0];
    check(hbDNNGetModelHandle(&model_, packed_, names[0]), "open model");

    check(hbDNNGetInputTensorProperties(&input_.properties, model_, 0), "read input");
    if (input_.properties.tensorType != HB_DNN_IMG_TYPE_NV12) throw std::runtime_error("lane model input is not NV12");
    in_h_ = input_.properties.validShape.dimensionSize[2];
    in_w_ = input_.properties.validShape.dimensionSize[3];
    stride_ = std::max(in_w_, input_.properties.alignedShape.dimensionSize[3]);
    input_.properties.alignedShape = input_.properties.validShape;
    input_.properties.alignedShape.dimensionSize[3] = stride_;
    input_memory_.allocate(static_cast<uint32_t>(stride_) * in_h_ * 3 / 2);
    input_.sysMem[0] = input_memory_.get();

    int32_t outputs = 0;
    check(hbDNNGetOutputCount(&outputs, model_), "count outputs");
    if (outputs < 1 || outputs > 2) throw std::runtime_error("expected a lane model with 1 or 2 outputs");
    for (int i = 0; i < outputs; ++i) {
      check(hbDNNGetOutputTensorProperties(&output_[i].properties, model_, i), "read output");
      output_memory_[i].allocate(output_[i].properties.alignedByteSize);
      output_[i].sysMem[0] = output_memory_[i].get();
      const char* output_name = nullptr;
      check(hbDNNGetOutputName(&output_name, model_, i), "read output name");
      if (std::string(output_name) == "lines") lines_ = i;
    }
    if (lines_ < 0) throw std::runtime_error("lane model has no output named lines");
    const auto& p = output_[lines_].properties;
    if (p.tensorType != HB_DNN_TENSOR_TYPE_F32) throw std::runtime_error("lane model scores are not floats");
    planar_ = p.validShape.dimensionSize[1] == 2;  // 1 x 2 x H x W, else 1 x H x W x 2
    if (!planar_ && p.validShape.dimensionSize[3] != 2)
      throw std::runtime_error("lane model scores have no pair of planes");
  }

  ~BpuLaneSegmenter() override {
    if (packed_) hbDNNRelease(packed_);
  }

  cv::Mat lines(const cv::Mat& y, const cv::Mat& uv) override {
    const cv::Mat small = nv12_resized(y, uv, in_h_, in_w_);
    auto* dst = static_cast<uint8_t*>(input_.sysMem[0].virAddr);
    for (int r = 0; r < small.rows; ++r) std::memcpy(dst + static_cast<size_t>(r) * stride_, small.ptr(r), in_w_);
    check(hbSysFlushMem(&input_.sysMem[0], HB_SYS_MEM_CACHE_CLEAN), "flush input");

    hbDNNTaskHandle_t task = nullptr;
    hbDNNTensor* outputs = output_.data();
    hbDNNInferCtrlParam control;
    HB_DNN_INITIALIZE_INFER_CTRL_PARAM(&control);
    check(hbDNNInfer(&task, &outputs, &input_, model_, &control), "start inference");
    const int32_t done = hbDNNWaitTaskDone(task, 0);
    hbDNNReleaseTask(task);
    check(done, "inference");
    hbDNNTensor& out = output_[lines_];
    check(hbSysFlushMem(&out.sysMem[0], HB_SYS_MEM_CACHE_INVALIDATE), "read result");

    const auto* data = static_cast<const float*>(out.sysMem[0].virAddr);
    const auto& a = out.properties.alignedShape.dimensionSize;
    const int height = out.properties.validShape.dimensionSize[planar_ ? 2 : 1];
    const int width = out.properties.validShape.dimensionSize[planar_ ? 3 : 2];
    if (planar_) return lines_mask(data, data + static_cast<size_t>(a[2]) * a[3], height, width, a[3], 1, y.size());
    return lines_mask(data, data + 1, height, width, a[2] * a[3], a[3], y.size());
  }

  std::string name() const override { return name_; }

 private:
  hbPackedDNNHandle_t packed_ = nullptr;
  hbDNNHandle_t model_ = nullptr;
  std::string name_;
  int in_h_ = 0, in_w_ = 0, stride_ = 0, lines_ = -1;
  bool planar_ = true;
  Memory input_memory_;
  std::array<Memory, 2> output_memory_;
  hbDNNTensor input_{};
  std::array<hbDNNTensor, 2> output_{};
};

}  // namespace

std::unique_ptr<LaneSegmenter> make_bpu_lane_segmenter(const std::string& model_path) {
  return std::make_unique<BpuLaneSegmenter>(model_path);
}

std::unique_ptr<Detector> make_bpu_detector(const std::string& model_path, float score, float light_score,
                                            double nms_iou) {
  return std::make_unique<BpuDetector>(model_path, score, light_score, nms_iou);
}

}  // namespace parallax

#else

namespace parallax {
std::unique_ptr<LaneSegmenter> make_bpu_lane_segmenter(const std::string&) {
  throw std::runtime_error("built without the BPU library: the lane model runs on the RDK X5 only");
}
std::unique_ptr<Detector> make_bpu_detector(const std::string&, float, float, double) {
  throw std::runtime_error("built without the BPU library: the perception node runs on the RDK X5 only");
}
}  // namespace parallax

#endif
