# Draft technical question for FusionPortable and PALoc maintainers

Could you help us reproduce fixed-map LiDAR trajectory evaluation for `20220216_corridor_day` in FusionPortable 2022? We are comparing native-range corridor localization and weak-direction geometry using the independent Leica prior. Three release details would resolve the remaining evaluation uncertainties.

1. Which Ouster firmware/ROS driver revision and sensor timestamp mode were used for recording? Does the LiDAR header denote the first valid column, and is there a recorded hardware-clock relationship between the Ouster stream and STIM300? A capture configuration or short original metadata extract would be sufficient.
2. For each public corridor reference file, what body frame and LiDAR scan time does the timestamp denote? Could you identify the PALoc exporter and the exact Leica PCD file, and confirm the fixed rigid transforms from both reference worlds to that PCD frame?
3. Are Leica station IDs, aligned scan poses, or per-station point clouds public for this release? We would use those data to verify that a local surface feature is repeatable across independently acquired stations. Is there a public release identifier or checksum for the independently merged PCD?

The existing public documentation and datasets already make the corridor study possible. These details would let us report the remaining timing and absolute-reference sensitivities accurately.

Public channels for a later author inquiry. [FusionPortable tools](https://github.com/fusionportable/fusionportable_dataset_tools) · [PALoc](https://github.com/JokerJohn/PALoc)
