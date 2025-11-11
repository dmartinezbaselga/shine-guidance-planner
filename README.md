# SHINE Guidance Planner

This repository contains the Guidance Planner for the paper:

```bibtex
@article{martinez2025shine,
  title={SHINE: Social Homology Identification for Navigation in Crowded Environments},
  author={Martinez-Baselga, Diego and de Groot, Oscar and Knoedler, Luzia and Riazuelo, Luis and Alonso-Mora, Javier and Montano, Luis},
  journal={The International Journal of Robotics Research},
  doi = {10.1177/02783649251344639},
  year={2025}
}
```
The original Guidance Planner was proposed in:
```bibtex
@INPROCEEDINGS{degroot2023globally,
  author={de Groot, Oscar and Ferranti, Laura and Gavrila, Dariu and Alonso–Mora, Javier},
  booktitle={2023 IEEE International Conference on Robotics and Automation (ICRA)}, 
  title={Globally Guided Trajectory Planning in Dynamic Environments}, 
  year={2023},
  volume={},
  number={},
  pages={10118-10124},
  doi={10.1109/ICRA48891.2023.10160379}}
```

The MPC server and the Learning Server are available as a separate packages. Please, go to the [main repo of the project](https://github.com/dmartinezbaselga/SHINE) for more information and installation instructions.


# Installation
This package is intended for ROS (tested with Noetic). You need to clone my ROSTools package, install dependencies and OpenMP and GSL:

```
git clone -b legacy https://github.com/oscardegroot/ros_tools.git
rosdep install --from-paths src --ignore-src -r -y
sudo apt-get install libgsl-dev libomp-dev
```

Then build the workspace:

```
catkin build guidance_planner
```

Check that `config->use_learning` is `true` to use it with SHINE learning server.

# Running
For an example on how to use the planner, see `src/example.cpp`. 

To run the example:
```
roslaunch guidance_planner example.launch
```

You should see the following:
![Example](docs/example.png)

For profiling information (i.e., computation times) go to `chrome://tracing/` in google chrome. Then click `load` and select `guidance_planner/profiler.json`. This should show some timings:
![Timing](docs/timing.png)
