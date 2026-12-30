# crop_box_filter

## Purpose

The `crop_box_filter` is a node that removes points with in a given box region. This filter is used to remove the points that hit the vehicle itself. A part of the vehicle that the box cannot hold can be given by the lidar's own fields: its points stay in the cloud and get the return type 255 (own vehicle), so that a map for parking can leave them out while everything else still sees them. There are two kinds:

- `own_part`: it returns itself. Every point on these beams at this distance is marked.
- `grazed_part`: the beams only graze it and return a mix of the part and of what lies behind it, a weak point anywhere along the beam. Such a point is marked only if it stands alone: a real thing returns on every beam that hits it.

## Inner-workings / Algorithms

`pcl::CropBox` is used, which filters all points inside a given box.

The points of a `grazed_part` are looked for in what the box has left. Candidates lie on its beams, are weak (`max_intensity`) and higher than `min_height`. A candidate's group grows from neighbor to neighbor (`neighbor_distance`, and across the shadow of the part). If it meets a point that is no candidate, or gets more than `max_points`, it is a real thing and nothing of it is marked.

## Inputs / Outputs

This implementation inherit `autoware::pointcloud_preprocessor::Filter` class, please refer [README](../README.md).

## Parameters

### Node Parameters

This implementation inherit `autoware::pointcloud_preprocessor::Filter` class, please refer [README](../README.md).

### Core Parameters

{{ json_to_markdown("sensing/autoware_pointcloud_preprocessor/schema/crop_box_filter_node.schema.json") }}

## Assumptions / Known limits

- A thing that lies wholly inside the window of a `grazed_part`, is dark and gives `max_points` points or fewer is taken for the part. So the window must be as narrow as the part's own points allow.
- A false point of a `grazed_part` with something real within `neighbor_distance` is not marked.

## (Optional) Error detection and handling

## (Optional) Performance characterization

## (Optional) References/External links

## (Optional) Future extensions / Unimplemented parts
