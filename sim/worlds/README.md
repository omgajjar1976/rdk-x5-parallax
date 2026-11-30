# Simulator worlds

| File | Scene | Built by |
|---|---|---|
| `rdk_city.wbt` + `rdk_city_net/` | City: the straight used by every scenario, with a zebra crossing, pedestrians, SUMO traffic | `../make_world.py` |
| `rdk_sf.wbt` + `rdk_sf_net/` | San Francisco (SoMa) streets with SUMO traffic, for further testing | generated from OpenStreetMap data |

Both worlds carry the stereo camera pair, a ground-truth depth sensor (used for scoring only) and the bridge controller.
They load PROTO models from the Webots R2025a repository, so the first start needs an internet connection.

## Credits
- City world and road network: adapted from the example city of [Webots](https://github.com/cyberbotics/webots) (Apache-2.0, Cyberbotics Ltd.).
- San Francisco road network and buildings: map data © [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors, available under the ODbL.
- Traffic simulation: [Eclipse SUMO](https://eclipse.dev/sumo/).
