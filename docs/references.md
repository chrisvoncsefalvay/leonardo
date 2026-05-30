# References

## Primary references

- dVRK wiki: <https://github.com/jhu-dvrk/sawIntuitiveResearchKit/wiki>
- dVRK User Guide, January 2019: <https://research.intusurg.com/images/2/26/User_Guide_DVRK_Jan_2019.pdf>
- Isaac Sim robot setup documentation: <https://docs.isaacsim.omniverse.nvidia.com/5.1.0/robot_setup/index.html>
- LeIsaac reference project: <https://github.com/lightwheelai/leisaac>

## Reference usage

The dVRK User Guide is the source for the initial 8 mm Large Needle Driver coupling matrix and the public DH table for the tool wrist.

The dVRK wiki and generated dVRK documentation are the source for shared configuration concepts: arm kinematics, instrument files, instrument naming and tool-specific coupling.

The Isaac Sim robot setup documentation is the source for the milestone 1 asset plan: USD robot setup, articulation configuration, drive tuning and validation.

LeIsaac is treated as a useful external reference for Isaac Lab teleoperation and dataset workflows. It is not a source architecture for LeOnardo, because LeOnardo keeps SO-101 and other devices as adapters rather than canonical robot models.

