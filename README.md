# isaacctl

A Rust CLI health doctor for coordinating a local workstation with remote
ROS/Isaac systems.

It checks the boring-but-important things that usually break remote simulation
and robotics workflows:

- SSH reachability
- Ping reachability
- Configured `ROS_DOMAIN_ID`
- Configured ROS 2 topics from `ros.expected_topics`
- Disk/memory
- NVIDIA GPU visibility through `nvidia-smi`
- Embedded system stats through `tegrastats` when available
- ROS 2 topic visibility
- Isaac process detection
- Common ports

## Build

```bash
cargo build --release
```

The binary will be:

```bash
./target/release/isaacctl
```

## Setup

Copy the config:

```bash
cp config.example.json config.json
```

Edit the machine names, hosts, users, and commands for your environment:

```json
{
  "local": {
    "name": "local-workstation",
    "ros_domain_id": "42"
  },
  "machines": {
    "machine-a": {
      "name": "machine-a",
      "host": "<remote-host>",
      "user": "<remote-user>",
      "ros_domain_id": "42",
      "setup_cmd": "<source-ros-setup>",
      "isaac_process_keywords": ["isaac-sim", "kit"],
      "ports": []
    },
    "machine-b": {
      "name": "machine-b",
      "host": "<remote-host>",
      "user": "<remote-user>",
      "ros_domain_id": "42",
      "setup_cmd": "<source-ros-setup>",
      "ports": []
    }
  },
  "ros": {
    "expected_topics": ["/clock", "/tf", "/tf_static"],
    "timeout_seconds": 4
  }
}
```

`setup_cmd` is optional, but useful when ROS is normally sourced from an
interactive shell file. Remote ROS checks run through `bash -lc` and prepend
this command before ROS-touching checks.

Any key under `machines` can be used with the `remote` command.

## Run

```bash
./target/release/isaacctl doctor --config config.json
```

Other commands:

```bash
./target/release/isaacctl local --config config.json
./target/release/isaacctl remote machine-a --config config.json
./target/release/isaacctl remote machine-b --config config.json
./target/release/isaacctl ros --config config.json
./target/release/isaacctl isaac --config config.json
```

## Example output

```text
Isaac Doctor

[PASS] local rust binary: running
[PASS] local ROS_DOMAIN_ID: 42
[PASS] machine-a ping: <remote-host>
[PASS] machine-a ssh: reachable
[PASS] machine-a NVIDIA GPU: detected
[WARN] machine-a Isaac process: not found using configured keywords
[WARN] machine-b ROS_DOMAIN_ID missing: expected 42
```

## Notes

This tool does not replace ROS 2 debugging. It is a first-pass lab sanity
checker.

If machines cannot see each other, check:

- same network / no VPN conflict
- SSH keys
- machines awake
- firewall
- same `ROS_DOMAIN_ID`
- Isaac ROS 2 bridge enabled
- DDS discovery/network interface
