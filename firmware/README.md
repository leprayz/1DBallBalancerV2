# Firmware

[Overview](../README.md) · [Software guide](../vision/README.md)

| Path | Content |
|---|---|
| [`balancer/`](balancer/balancer.ino) | moves the beam to the angle the laptop sends, with limited speed and acceleration. Stops if the laptop goes quiet |
| [`stepper_test/`](stepper_test/stepper_test.ino) | moves the motor by hand from the Serial Monitor, to check the wiring |
| [`upload.py`](upload.py) | compiles and uploads a sketch: `python upload.py COM6 --build balancer` |
