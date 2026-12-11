# The lane-line network

`train_lane.py`: our own small network (375k parameters), made only of what the X5's BPU quantises well: 3x3 convolutions, batch norm,
ReLU and nearest upsampling. It takes the camera picture shrunk to 320x176 and marks lane-line pixels at 160x88.

It is taught by [TwinLiteNet](https://github.com/chequanghuy/TwinLiteNet) (chequanghuy et al., MIT licence, BDD100K weights) run in
float on the laptop: TwinLiteNet's outputs on simulator camera frames are the training labels. TwinLiteNet itself does not survive
quantisation for the X5 (its line pixels fall to about 30 %; see benchmarks/). Neither its code nor its weights are in this repository.

**Trained and tested on simulator roads only** (our town and the city world). Nothing is claimed about real roads.

    # teacher: TwinLiteNet's model/TwinLite.py and pretrained/best.pth in <folder>
    python trace_lane.py <folder> twinlite_640x352.ts 352 640
    python train_lane.py train twinlite_640x352.ts lanelines.pt <frame folders> --val <unseen frame folder>
    python train_lane.py trace lanelines.pt ../../sim/standin/models/lanelines_320x176.ts    # laptop stand-in
    python train_lane.py onnx  lanelines.pt lanelines.onnx                                  # for the X5
    python make_cal.py <camera frames, png> cal
    hb_mapper makertbin --config config.yaml --model-type onnx                              # X5 compiler (OpenExplorer)
    python check_quantized.py out/lanelines_bayese_320x176_nv12_quantized_model.onnx ../../sim/standin/models/lanelines_320x176.ts <frames>

**Run `check_quantized.py` before any build goes to the board.** The compiler's own similarity figure stays high for builds that mark
broken lines. Frames come from laptop drives: `DUMP_FRAMES=<folder>,0,9999,5` (sim/standin/stereo_yolo_laptop.py).

On the board: `LANE_BIN=<file.bin> ./deploy.sh` copies it to `~/parallax_models/lanelines_bayese_320x176_nv12.bin`; both perception
nodes load it when it is there, `lane_model:=none` turns it off.
