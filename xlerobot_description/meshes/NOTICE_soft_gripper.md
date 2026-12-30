# XLeRobot soft gripper meshes: soft_fin_finger.stl, XLeRobot_holder_fixed.stl, XLeRobot_holder_moving.stl

Geometry: XLeRobot soft fin-ray gripper (Fin Ray finger, fixed and moving fin holders), from[Vector-Wangel/XLeRobot](https://github.com/Vector-Wangel/XLeRobot) `hardware/SO101_soft_fin.stl`, Apache License 2.0

Prepared and assembled onto the stock SO-101 jaws by PickNik Robotics in [moveit_pro_example_ws](https://github.com/PickNikRobotics/moveit_pro_example_ws) (PR #929), files at commit `e4044d21cef96ec9bdf9efcb91e6b30d85a678d9` (package BSD 3-Clause)
  - `src/so101_base_config/description/assets/soft_fin_finger.stl`
  - `soft_fin_fixed_jaw.stl`
  - `soft_fin_moving_jaw.stl`

PickNik fitted each holder onto the stock part it replaces (in that part's mesh frame) and placed the finger by its screw bores

## License of PickNik's prepared meshes

moveit_pro_example_ws (`LICENSE` at the commit above) is BSD 3-Clause; its notice, kept with the meshes as it requires:

```text
BSD 3-Clause License

Copyright (c) 2023 PickNik Inc.
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
```
