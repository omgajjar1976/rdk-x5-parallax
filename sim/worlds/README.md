# Simulator worlds

| World | Scene | Built by | Settings |
|---|---|---|---|
| `rdk_city.wbt` + `rdk_city_net/` | City: wide 5.38 m lanes, a zebra crossing, signals and painted stop lines at the two junctions on the route | `../make_world.py` | `city.json` |
| `rdk_sf.wbt` + `rdk_sf_net/` | San Francisco (SoMa): narrow 3.5 m lanes, one-way streets with several lanes, no signals | `../make_sf_world.py` | `sf.json` (written by the builder) |

Both worlds drive the **same car** (`../ego_car.py`): stereo camera pair, front LiDAR, gyro and wheel sensors, plus a
ground-truth depth sensor used for scoring only. Each has a parked car, two crossing pedestrians and SUMO traffic.

`<world>.json` holds what differs between worlds: the lane width (the only value the car itself is given, as a map
would), where the test objects stand, and where an empty-road run ends.

```
sim/scenarios/drive_test.sh 150 city
STEER=true sim/scenarios/drive_test.sh 200 sf
```

Not yet in San Francisco: lead-car and cut-in scenarios, the junction start positions and the dashboard's true-lane line
(these still use city routes). The San Francisco world needs steering on (`STEER=true`) and takes longer to load.

They load PROTO models from the Webots R2025a repository, so the first start needs an internet connection.

## Credits
- City world and road network: adapted from the example city of [Webots](https://github.com/cyberbotics/webots) (Apache-2.0, Cyberbotics Ltd.).
- San Francisco road network and buildings: map data © [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors, available under the ODbL.
- Traffic simulation: [Eclipse SUMO](https://eclipse.dev/sumo/).
