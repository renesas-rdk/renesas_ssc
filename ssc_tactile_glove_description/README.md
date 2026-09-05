# ssc_tactile_glove_description

Minimal URDF/xacro description for the **Renesas SSC Tactile Glove** — a 7-pad capacitive tactile sensor based on the RAA2S470XEVB evaluation board.

Provides a single `glove_base` attachment frame so downstream ros2_control URDFs have a valid link tree. The tactile pad names and state interfaces are declared by `ssc_tactile_glove_ros2_control`, not by visual URDF links.

## Contents

| Path | Purpose |
|------|---------|
| `urdf/ssc_tactile_glove_macro.xacro` | Reusable xacro macro `ssc_tactile_glove` that instantiates `${prefix}glove_base` under the requested parent link. |
| `urdf/ssc_tactile_glove.urdf.xacro` | Standalone top-level URDF (world + macro) for validation and integration. |

## Quick start

This package only ships URDF/xacro. For end-to-end bringup with
`controller_manager`, `robot_state_publisher`, and `foxglove_bridge`, use
[`ssc_tactile_glove_bringup`](../ssc_tactile_glove_bringup):

```bash
ros2 launch ssc_tactile_glove_bringup ssc_tactile_glove.launch.py use_mock_hardware:=true
```

## Using the macro in your own URDF

```xml
<xacro:include filename="$(find ssc_tactile_glove_description)/urdf/ssc_tactile_glove_macro.xacro"/>

<xacro:ssc_tactile_glove parent="base_link" prefix="">
  <origin xyz="0 0 0.05" rpy="0 0 0"/>
</xacro:ssc_tactile_glove>
```

## Pad layout

Seven pads are exposed (channel order matches the RAA2S470XEVB):

`pinky` · `ring` · `middle` · `index` · `thumb` · `palm` · `aux`

## License

Apache-2.0 — © Renesas Electronics Corporation.
