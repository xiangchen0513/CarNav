# Cartographer Mapping Config

`carto_2d_mapping.lua` is the 2D SLAM configuration for the CarNav robot.

`mapping.launch.py` starts:

- `cartographer_node`
- `cartographer_occupancy_grid_node`
- optional RViz with `carto_mapping.rviz`

Map output follows the repo convention:

- pbstream: `src/map/map_xxx.pbstream`
- map image: `src/map/map_xxx.pgm`
- map yaml: `src/map/map_xxx.yaml`

The generated YAML should use a basename image reference such as:

- `image: map_xxx.pgm`

Do not leave a path prefix like `src/map/` in the YAML `image:` field, or
`nav2_map_server` may fail to resolve the map image correctly.

To save the current Cartographer state as pbstream:

```bash
ros2 run carto_mapping save_pbstream -- \
  --filename src/map/map_xxx.pbstream \
  --include-unfinished-submaps
```

To export a saved pbstream:

```bash
ros2 run carto_mapping export_map -- \
  --pbstream-file src/map/map_xxx.pbstream \
  --map-name xxx
```

If export_map aborts with a cairo surface format check failure, the pbstream
usually was saved before Cartographer had any complete submap slices. Re-save
the map after more submaps finish, or keep `--include-unfinished-submaps`
enabled while dumping a live mapping session.

For live mapping visualization, use `ros2 launch bringup run_slam.launch.py`.
