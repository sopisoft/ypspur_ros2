# ypspur_ros2

ROS2 wrapper for ypspur-coordinator

## Requirements

- `pixi`

## Development

```bash
pixi install
pixi run build
pixi run test
```

Jazzy is the default environment. To use ROS 2 Lyrical:

```bash
pixi install -e lyrical
pixi run -e lyrical build
pixi run -e lyrical test
```
