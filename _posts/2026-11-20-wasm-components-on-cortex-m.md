---
title: "Components Meet Microcontrollers: Drone Flight Controller Components Run Natively on a Cortex-M7"
author: 
 - "Christof Petig"
 - "Ralf Anton Beier"
github_name: "cpetig"
date: "2026-11-20"
excerpt: "A quadcopter flight controller, written in Rust as three separate WebAssembly components, runs as native machine code on an Arm Cortex-M7, without any WebAssembly runtime on the device."
---

The WebAssembly Component Model is used more and more on servers and in browsers: Components with typed interfaces (WIT), written in different languages, combined into one application and isolated from each other by default. Small microcontrollers were left out so far. These are the chips that run motors, sensors and flight controllers, with a few hundred kilobytes of RAM and no operating system in the classic sense.

We are really happy to report that this has changed. A quadcopter flight controller, written in Rust as three separate WebAssembly components, now runs as **native machine code on an Arm Cortex-M7**, without any WebAssembly runtime on the device. And it computes exactly the same motor commands as the same components running in Wasmtime.

This post explains how it works and what is still open.

## Why not just use a runtime?

WebAssembly on microcontrollers is not new. Interpreters like [wasm3](https://github.com/wasm3/wasm3) and [WAMR](https://github.com/bytecodealliance/wasm-micro-runtime), and ahead-of-time compilers like WAMR's AOT mode and [aWsm](https://github.com/gwsystems/aWsm), have shown that Wasm fits on small devices. But they run plain core modules, not components. Components so far needed a component-aware runtime like Wasmtime, which can now be trimmed down to 160 to 300 KB on a Cortex-M4F[^wasmtime].

On small controllers flash and loop time are scarce. And nothing is loaded dynamically there: All components and the connections between them are known when the firmware is built. So the work a runtime does at startup can be done once ahead of time, e.g. in CI or during a software update. We wanted to see whether we can get rid of the runtime completely.

## Converting components at build time

Two open-source tools from the [PulseEngine](https://github.com/pulseengine) project do this:

- [meld](https://github.com/pulseengine/meld) *fuses* several components into one ordinary core module. It connects the imports of one component to the exports of another and generates the glue code that copies data between them.
- [synth](https://github.com/pulseengine/synth) compiles this core module into native Arm code (Thumb-2). The result is an object file, which links into existing firmware like any C library.

As meld's output is an ordinary core module, it isn't tied to synth. Basically meld brings components to any existing Wasm runtime, including wasm3, WAMR and aWsm, without changing them.

Fusing has a downside: Either the components share one memory, then they are no longer isolated from each other and we have to trust them to behave. Or meld keeps one memory per component, which the runtime or compiler then has to support. For this post we used shared memory (see the outlook for isolation).

## A drone flight controller as a realistic example

We wanted a workload with real safety and timing requirements: The inner flight control of a quadcopter, taken from [relay](https://github.com/pulseengine/relay). It is split into three components:

| Component | What it does |
|---|---|
| **estimator** | A Kalman filter: Estimates attitude, velocity and position from the IMU, GNSS and magnetometer |
| **flight-control** | Turns the estimate and a target into motor commands, including detection of a failed rotor |
| **split** | Connects the other two and adds the flight supervisor (arming, flight modes, geofence, failsafes) |

Simplified, the connector runs the estimator and hands the result to the controller:

```rust
fn step(sensors: SensorFrame, target: Waypoint) -> MotorPwm {
    let nav = estimator::step(sensors, *LAST_FLYING.0.borrow());
    let out = flight_control::step(nav, sensors, target);
    *LAST_FLYING.0.borrow_mut() = out.flying;
    out.motors
}
```

The components wrap the same Rust code the native flight stack runs. They are built with the standard Bytecode Alliance tools (`cargo component`), without WASI and without anything microcontroller specific. For memory allocation each component uses a fixed 8 KiB area which is reset on every call. So allocation takes constant time and memory never grows, which is what a hard real-time loop needs.

## From components to firmware

![Flowchart: the estimator, flight-control and split components are combined by wac plug into one composed component. That component runs in Wasmtime for simulation, or is fused by meld, compiled by synth into a Thumb-2 object, and linked into the PX4 flight stack on the Cortex-M7 board.](/articles/img/2026-11-20-cortex-m/components-to-firmware.svg)

[`wac`](https://github.com/bytecodealliance/wac) combines the three components into one, and this single file takes two paths. On a PC it runs in Wasmtime inside a flight simulator, for development and debugging. For the drone, meld fuses it and synth compiles it to Arm code. A small [PX4](https://px4.io) module links this code and calls it at loop rate. The whole controller is about 123 KiB of code[^size].

## Checking that both paths agree

For flight software the compiled Arm code has to behave exactly like the Wasm code. We don't need a board to test this: A small Linux program runs the Arm code in the `qemu-arm` emulator, and a second one runs the original component in Wasmtime. A scripted flight is sent to both and every reply is compared bit for bit: Motor commands, flight mode, failsafe flags and position. Over 4,003 control steps (arming, take-off and a failsafe landing) both agree exactly. Earlier runs in the Gazebo simulator, including a rotor failing mid-flight, gave the same result.

## Testing on hardware

![Hardware in the loop setup shown by the OSxCAR project: A drone is connected via USB and ethernet to a computer](/articles/img/2026-11-20-cortex-m/RelayDrone.webp)

Then we flashed the PX4 module onto the flight controller of our Holybro X500 quadcopter, a Pixhawk FMU-v6XRT with an NXP i.MX RT1176 (Cortex-M7). The simulator runs on a laptop, the controller on the board, connected over Ethernet. The board answers the same requests as the Wasmtime host, so the simulator can't tell them apart.

We ran the same scripted flight. Every reply of the board matches the one from Wasmtime:

```text
PASS: 4003 ticks bit-identical (motors, mode, failsafe, position); modes seen [0, 1, 2, 5], peak summed thrust 2.36

nsh> falcon_cascade status
INFO  [falcon_cascade] cascade: steps=4003 configures=1 pilot=6 state=4003
INFO  [falcon_cascade] cascade step time: last=1485 us mean=1224 us max=3271 us over 4003 steps since configure
INFO  [falcon_cascade] cascade errors: marshal=0 range=0 decode=0
```

One step of the whole controller takes 1.2 ms on average and 3.3 ms at worst (including interruptions by higher priority tasks). This fits into the 4 ms budget of a 250 Hz loop. At 400 Hz it fits on average, but not in the worst case, so this needs a decision or less work per step.

<!-- TODO: photo or video. -->

## Thanks to the ecosystem

This builds on a lot of work by others. The Component Model is specified precisely enough to do all of this ahead of time. WAMR, wasm3, aWsm and others showed that WebAssembly runs on small devices. `wit-bindgen`, `wac` and `wasm-tools` took the components from Rust source to a combined binary without any custom step. Wasmtime was our reference for every comparison above. Thanks to all the people who have created this ecosystem over the past years!

## What comes next

**Smaller memories.** Each component uses only 17 to 18 KiB of its 64 KiB memory page. meld can pack all three into 53 KiB, and with the [custom page sizes](https://github.com/WebAssembly/custom-page-sizes) proposal the board only has to provide exactly these bytes instead of 192 KiB. Both variants already pass the comparison against Wasmtime.

**Isolation.** For now all components share one memory. meld can already keep one memory per component, and synth can describe these memories for the memory protection unit (MPU), the hardware that stops code from touching memory it doesn't own. Still missing: Compiling such modules for microcontrollers and actually setting up the MPU. Switching the MPU costs some cycles on every call between components, while checking every memory access in software slows down long loops. So we plan to pick the cheaper option per function.

**Evidence for safety engineers.** meld and synth are tested against the wit-bindgen and official Wasm test suites, and their core transformations are backed by machine-checked Rocq proofs. [witness](https://github.com/pulseengine/witness) measures test coverage directly on the components. synth also maps the Arm code back to Rust source lines and computes worst-case execution times (only Cortex-M3/M4 yet).

**Beyond drones.** Sensor drivers, failsafes and mission logic are next, each as its own component. Motor controllers, industrial PLCs, automotive ECUs and medical devices have the same constraints, so they can follow the same path, either with synth or with the runtime they already use.

## Try it

The components are open source in [pulseengine/relay](https://github.com/pulseengine/relay) (`wit/falcon-cascade` and `wasm/cm/cascade-*`), and so are meld and synth. Our PX4 module isn't published (yet), but the path to the Arm object is only four steps:

```bash
git clone https://github.com/pulseengine/relay && cd relay

# three components
export CARGO_TARGET_DIR=$PWD/target/cm
export RUSTFLAGS="-C link-arg=--emit-relocs -C link-arg=-zstack-size=8192 -C link-arg=--export=__heap_base -C link-arg=--export=__data_end"
for c in estimator control split; do
  (cd wasm/cm/cascade-$c && cargo component build --release --target wasm32-unknown-unknown --no-default-features)
done
cm=$CARGO_TARGET_DIR/wasm32-unknown-unknown/release

# one combined component, this one also runs in Wasmtime
wac plug --plug $cm/falcon_cascade_estimator_cm.wasm --plug $cm/falcon_cascade_control_cm.wasm \
    $cm/falcon_cascade_split_cm.wasm -o cascade.wasm

# one core module
meld fuse --memory shared --address-rebase --exports world -o fused.wasm cascade.wasm

# one Thumb-2 object file
synth compile fused.wasm --target cortex-m7 --relocatable --all-exports \
    --embedder-data-init --embedder-global-init -o cascade.o
synth verify-embedder cascade.o
```

To use the object, link it into your firmware and pass the location of its memory in three reserved registers, as described in synth's embedder ABI document.

Toolchain used for this post: meld 0.67.0, synth 0.89.2, wac-cli 0.12.0, cargo-component 0.21.1, wasm-tools 1.263.0, Wasmtime 50.0.1.

We are curious what others will build with this.

[^wasmtime]: Wasmtime 52.0.0-dev with the Pulley interpreter, including dependent crates: 160 KB core Wasm, 210 KB with the Component Model, 300 KB with async.

[^size]: We already know how to reduce this on the Wasm side, once it becomes necessary. Simpler experiments needed less than 8 KB of flash and a handful of bytes of RAM.
