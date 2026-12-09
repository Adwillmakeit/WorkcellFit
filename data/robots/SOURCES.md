# Robot description sources

Everything under this directory is third-party description data, copied
unmodified. Meshes are collision geometry only; the visual `.dae` files were
deliberately not downloaded (9.7 MB, and this project collides, it does not
render).

## UR10e

| | |
|---|---|
| Upstream repository | `UniversalRobots/Universal_Robots_ROS2_Description` |
| Branch | `ros2` |
| Commit | `85d2ad8d1526ee6c0f21dca94e1e697c83706b71` |
| `package.xml` version | 2.2.1 |
| Retrieved | 2026-12-08 |
| License | BSD-3-Clause (see `LICENSE`, copyright Universal Robots A/S) |
| Files | 18 |
| Total size | 499896 bytes (488 KiB) |

Downloaded one file at a time from
`https://raw.githubusercontent.com/UniversalRobots/Universal_Robots_ROS2_Description/85d2ad8d1526ee6c0f21dca94e1e697c83706b71/<path>`, so every file below is
pinned to that commit.

License note: `package.xml` declares BSD-3-Clause for the package and, in a
separate entry, Universal Robots' "Terms and Conditions for Use of Graphical
Documentation" for the UR20 meshes. No UR20 files are used here.

Two files are not in the UR10e-specific set but are referenced unconditionally
by it, so the tree would not expand without them: `urdf/ur.ros2_control.xacro`
(included from inside the `ur_robot` macro) and `config/initial_positions.yaml`
(the default of the `initial_positions_file` argument).

### Files

| Path | Bytes | SHA-256 |
|---|---:|---|
| `config/initial_positions.yaml` | 127 | `19456f7115a4f319ed415c327f19d2834745a6167deaa45efc357c6945d6b5d9` |
| `config/ur10e/default_kinematics.yaml` | 640 | `4bf9a0dfdeb73d7a8b43171fd8a2cedffa9eaf6e342857df44229380e4ad2e49` |
| `config/ur10e/joint_limits.yaml` | 2871 | `287ea8364384daf9802e1c1446f6f4ee751b97254b3a5537544f62b42843f9b1` |
| `config/ur10e/physical_parameters.yaml` | 1587 | `fbbc52a20b8ec32eb4e38ae00f876575b4627ee6fe4cd89a6e300ee1da16d767` |
| `config/ur10e/visual_parameters.yaml` | 2195 | `09ff7b9466ecf1ac7598a513be9c0e4ea87ceb6d7cc9296520e0bc3d0998020a` |
| `LICENSE` | 1459 | `143077f9f6a8de5a99f78c2c2472801fb53cf240277ef661642f079b9acdfff8` |
| `meshes/ur10e/collision/base.stl` | 22984 | `8a214f3f650e703fa081bd4bd8b1caeb0667598bec22d8b0e572efb97d06e957` |
| `meshes/ur10e/collision/forearm.stl` | 67284 | `7005ed835336ec03ce6a299a356c774bfe2ba989051e37b2a66406173dcb3c96` |
| `meshes/ur10e/collision/shoulder.stl` | 85284 | `3f7c5f7ee742cf2d57130829be9f20b25625b3513d676ac5e20ca46ae84fd528` |
| `meshes/ur10e/collision/upperarm.stl` | 93784 | `663a935951c802b1c16ad7478e7ce754b2d48efb828bbe5d3915fb6bb51cd7db` |
| `meshes/ur10e/collision/wrist1.stl` | 66984 | `1408c3a0a29385fefe30ed44fceca56d2254f51ea93c75c404976816992324cc` |
| `meshes/ur10e/collision/wrist2.stl` | 89184 | `4b9e74eab991af3dc9d38c3dfaad2c5bc69591fadc855f7966627ba4d0956579` |
| `meshes/ur10e/collision/wrist3.stl` | 6984 | `7038904dd03dfea56212191ac61d26746b379dbddfd517b905e13c01e1c12e6a` |
| `urdf/inc/ur_common.xacro` | 15820 | `8c666d84aba6bbddd232c870c94ab2c8472ef5def86a7f4cfc9b65ff679c4379` |
| `urdf/inc/ur_transmissions.xacro` | 2669 | `85096b2102ef26cb11313956e9ba737f3fae63a0b702108f8cf3253de1cdadf3` |
| `urdf/ur.ros2_control.xacro` | 17171 | `0f65d81e7afec6b53d146198fd4315d4bafc7b50c04c991ecd0e789261ee2653` |
| `urdf/ur.urdf.xacro` | 5398 | `f80a7236cad0a896541036468e2ef8ef2ca60e1b44232a60750ddf094b75bba1` |
| `urdf/ur_macro.xacro` | 17471 | `d82c99e30aacb58e335b4342c04794c5591812cba3a3638d4ecc275f0a58ed3a` |
