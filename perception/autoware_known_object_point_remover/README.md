# autoware_known_object_point_remover

Every lidar point belongs to one object only.

Euclidean clustering joins what stands closer than its tolerance (0.7 m), so a barrier and the car parked at it are one cluster. The
merger behind it then has to guess from the outlines whether that cluster is the car (delete it) or something else (keep it). Both
guesses are wrong for such a cluster: deleting it takes the barrier away from the planner.

This node stands between the shape estimation and the merger. It

1. takes the points inside the known objects (the detector's boxes, cylinders and outlines, grown by `known_object_margin`) out of the
   unknown clusters;
2. clusters what is left with the parameters of the first clustering and estimates its shape.

Unknown clusters without such points and clusters that already have a class pass unchanged. The merger needs no overlap test for its
output (`remove_overlapped_unknown_objects: false`). `detection_by_tracker` still gets the whole clusters.

| Topic                   | Type                                             |                                    |
| ----------------------- | ------------------------------------------------ | ---------------------------------- |
| `~/input/clusters`      | `tier4_perception_msgs/DetectedObjectsWithFeature` | clusters with points and shapes    |
| `~/input/known_objects` | `autoware_perception_msgs/DetectedObjects`       | the detector's validated objects   |
| `~/output/objects`      | `autoware_perception_msgs/DetectedObjects`       | the clusters without known objects |

| Parameter             | Default | Description                                                                                   |
| --------------------- | ------- | --------------------------------------------------------------------------------------------- |
| `known_object_margin` | 0.2 m   | how far a known object's own points may lie outside its shape (median 0.10 m on 2026-12-23)   |
| `sync_queue_size`     | 20      | as in the merger                                                                              |
| the clustering's      |         | the launch file loads the parameter file of the clustering, so both stay the same             |
