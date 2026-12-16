| Distro | Develop branch | Releases | Stable release |
| ---    | ---            | ---      |  ---      |
| ROS2 Humble  (u22.04) | [![Build Status](https://build.ros2.org/job/Hdev__pose_cov_ops__ubuntu_jammy_amd64/badge/icon)](https://build.ros2.org/job/Hdev__pose_cov_ops__ubuntu_jammy_amd64/) | [![Build Status](https://build.ros2.org/job/Hbin_uJ64__pose_cov_ops__ubuntu_jammy_amd64__binary/badge/icon)](https://build.ros2.org/job/Hbin_uJ64__pose_cov_ops__ubuntu_jammy_amd64__binary/) <br> [![Build Status](https://build.ros2.org/job/Hbin_ujv8_uJv8__pose_cov_ops__ubuntu_jammy_arm64__binary/badge/icon)](https://build.ros2.org/job/Hbin_ujv8_uJv8__pose_cov_ops__ubuntu_jammy_arm64__binary/)  | [![Version](https://img.shields.io/ros/v/humble/pose_cov_ops)](https://index.ros.org/?search_packages=true&pkgs=pose_cov_ops) |
| ROS 2 Jazzy @ u24.04 | [![Build Status](https://build.ros2.org/job/Jdev__pose_cov_ops__ubuntu_noble_amd64/badge/icon)](https://build.ros2.org/job/Jdev__pose_cov_ops__ubuntu_noble_amd64/) | [![Build Status](https://build.ros2.org/job/Jbin_uN64__pose_cov_ops__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Jbin_uN64__pose_cov_ops__ubuntu_noble_amd64__binary/) <br> [![Build Status](https://build.ros2.org/job/Jbin_unv8_uNv8__pose_cov_ops__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Jbin_unv8_uNv8__pose_cov_ops__ubuntu_noble_arm64__binary/) <br> [![Build Status](https://build.ros2.org/job/Jbin_rhel_el964__pose_cov_ops__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Jbin_rhel_el964__pose_cov_ops__rhel_9_x86_64__binary/) | [![Version](https://img.shields.io/ros/v/jazzy/pose_cov_ops)](https://index.ros.org/?search_packages=true&pkgs=pose_cov_ops) | 
| ROS2 Lyrical (u26.04) | [![Build Status](https://build.ros2.org/job/Ldev__pose_cov_ops__ubuntu_resolute_amd64/badge/icon)](https://build.ros2.org/job/Ldev__pose_cov_ops__ubuntu_resolute_amd64/) | [![Build Status](https://build.ros2.org/job/Lbin_uR64__pose_cov_ops__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Lbin_uR64__pose_cov_ops__ubuntu_resolute_amd64__binary/) <br> [![Build Status](https://build.ros2.org/job/Lbin_armv8_uRv8__pose_cov_ops__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Lbin_armv8_uRv8__pose_cov_ops__ubuntu_resolute_arm64__binary/) <br> [![Build Status](https://build.ros2.org/job/Lbin_rhel_el1064__pose_cov_ops__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Lbin_rhel_el1064__pose_cov_ops__rhel_10_x86_64__binary/) <br> [![Build Status](https://build.ros2.org/job/Lbin_fedora_fc4364__pose_cov_ops__fedora_43_x86_64__binary/badge/icon)](https://build.ros2.org/job/Lbin_fedora_fc4364__pose_cov_ops__fedora_43_x86_64__binary/)  | [![Version](https://img.shields.io/ros/v/lyrical/pose_cov_ops)](https://index.ros.org/?search_packages=true&pkgs=pose_cov_ops) |
| ROS2 Rolling (u26.04) | [![Build Status](https://build.ros2.org/job/Rdev__pose_cov_ops__ubuntu_resolute_amd64/badge/icon)](https://build.ros2.org/job/Rdev__pose_cov_ops__ubuntu_resolute_amd64/) | [![Build Status](https://build.ros2.org/job/Rbin_uR64__pose_cov_ops__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Rbin_uR64__pose_cov_ops__ubuntu_resolute_amd64__binary/) <br> [![Build Status](https://build.ros2.org/job/Rbin_unv8_uRv8__pose_cov_ops__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Rbin_unv8_uRv8__pose_cov_ops__ubuntu_resolute_arm64__binary/) <br> [![Build Status](https://build.ros2.org/job/Rbin_rhel_el1064__pose_cov_ops__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Rbin_rhel_el1064__pose_cov_ops__rhel_10_x86_64__binary/) <br> [![Build Status](https://build.ros2.org/job/Rbin_fedora_fc4464__pose_cov_ops__fedora_44_x86_64__binary/badge/icon)](https://build.ros2.org/job/Rbin_fedora_fc4464__pose_cov_ops__fedora_44_x86_64__binary/)  | [![Version](https://img.shields.io/ros/v/rolling/pose_cov_ops)](https://index.ros.org/?search_packages=true&pkgs=pose_cov_ops) |

pose_cov_ops
============

MRPT C++ library-wrapper for SE(2) and SE(3) poses and points geometric operations with uncertainty.

Example ROS node projects to show how to use `pose_cov_ops` in your code: 
* For ROS 1: https://github.com/mrpt-ros-pkg/pose_cov_ops_example_ros1_package
* For ROS 2: https://github.com/mrpt-ros-pkg/pose_cov_ops_example_ros2_package

Docs: https://wiki.ros.org/pose_cov_ops

## Provided functionality

See the C++ API documentation for the namespace
[pose_cov_ops](http://docs.ros.org/kinetic/api/pose_cov_ops/html/namespacepose__cov__ops.html).

This module provides implementations for the **four main operations**
between poses (**p**,**p1**,**p2**) and points (**a**), which are the
following (using the "o plus" and "o minus" notation):

1\. **p1** \&oplus; **p2** : Composition of two poses **p1** and **p2**:
the resulting pose is **p2** "as if" **p1** was the new origin of
coordinates for **p2**.

2\. **p2** \&ominus; **p1** : Inverse composition of two poses **p1**
and **p2**: the resulting pose is **p2** "as seen from" **p1**.

3\. **p** \&oplus; **a** : Composition of a pose **p** and a point
**a**: the resulting point is **a** "as if" **p** was the new origin
of coordinates of **a**.

4\. **a** \&ominus; **p** : Inverse composition of a pose **p** and a
point **a**: the resulting point is **a** "as seen from" **p**.

Is better to illustrate these operations graphically:

  -- ------------------------------------------------------------------------------------------------- --
     <:99%> ![attachment:mrpt_geometry_poses_explained.png](doc/mrpt_geometry_poses_explained.png)   
  -- ------------------------------------------------------------------------------------------------- --

## Examples of usage



```cplusplus
#include <mrpt_cov_ops/mrpt_cov_ops.h>

...
geometry_msgs::PoseWithCovariance p1, p2, p;

// p = p1 (+) p2
// Pose composition, including uncertainty in both p1 and p2:
pose_cov_ops::compose(p1,p2,  p);

...
geometry_msgs::Pose p1;
geometry_msgs::PoseWithCovariance p2, p;

// p = p1 (+) p2
// Pose composition, including uncertainty only in p2 (and in the output, obviously!):
pose_cov_ops::compose(p1,p2,  p);
```



## References

Further references on the geometry and the maths behind these functions:

- <https://www.mrpt.org/tutorials/programming/maths-and-geometry/2d_3d_geometry/>

<!-- -->

- *A tutorial on SE(3) transformation parameterizations and on-manifold
  optimization*, J.L. Blanco, Technical report, 2010
  [PDF](https://ingmec.ual.es/~jlblanco/papers/jlblanco2010geometry3D_techrep.pdf).
