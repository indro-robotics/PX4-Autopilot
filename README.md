# PX4 Drone Autopilot

[![Releases](https://img.shields.io/github/release/PX4/PX4-Autopilot.svg)](https://github.com/PX4/PX4-Autopilot/releases) [![DOI](https://zenodo.org/badge/22634/PX4/PX4-Autopilot.svg)](https://zenodo.org/badge/latestdoi/22634/PX4/PX4-Autopilot)

[![Build Targets](https://github.com/PX4/PX4-Autopilot/actions/workflows/build_all_targets.yml/badge.svg?branch=main)](https://github.com/PX4/PX4-Autopilot/actions/workflows/build_all_targets.yml) [![SITL Tests](https://github.com/PX4/PX4-Autopilot/workflows/SITL%20Tests/badge.svg?branch=master)](https://github.com/PX4/PX4-Autopilot/actions?query=workflow%3A%22SITL+Tests%22)

[![Discord Shield](https://discordapp.com/api/guilds/1022170275984457759/widget.png?style=shield)](https://discord.gg/dronecode)

This repository holds the [PX4](http://px4.io) flight control solution for drones, with the main applications located in the [src/modules](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules) directory. It also contains the PX4 Drone Middleware Platform, which provides drivers and middleware to run drones.

PX4 is highly portable, OS-independent and supports Linux, NuttX and MacOS out of the box.

* Official Website: http://px4.io (License: BSD 3-clause, [LICENSE](https://github.com/PX4/PX4-Autopilot/blob/main/LICENSE))
* [Supported airframes](https://docs.px4.io/main/en/airframes/airframe_reference.html) ([portfolio](https://px4.io/ecosystem/commercial-systems/)):
  * [Multicopters](https://docs.px4.io/main/en/frames_multicopter/)
  * [Fixed wing](https://docs.px4.io/main/en/frames_plane/)
  * [VTOL](https://docs.px4.io/main/en/frames_vtol/)
  * [Autogyro](https://docs.px4.io/main/en/frames_autogyro/)
  * [Rover](https://docs.px4.io/main/en/frames_rover/)
  * many more experimental types (Blimps, Boats, Submarines, High Altitude Balloons, Spacecraft, etc)
* Releases: [Downloads](https://github.com/PX4/PX4-Autopilot/releases)

## InDro Robotics Fork

Branch `PX4-InDro` holds the airframes `3040_indro_x8` and `4027_indro_endurance` and the choice of range finder described here.

### Choice of Range Finder

EKF2 uses one downward range finder at a time. Three parameters set the order of choice as the DroneCAN node ids of the range finders; `0` leaves a place empty.

| Parameter | Default | Meaning |
|---|---|---|
| `EKF2_RNG_ID1` | 0 | Node id of the first choice |
| `EKF2_RNG_ID2` | 0 | Node id of the second choice |
| `EKF2_RNG_ID3` | 0 | Node id of the third choice |
| `EKF2_RNG_RADAR` | 1 | `0` leaves every radar range finder out of the height estimate and of the optical flow distance |
| `EKF2_RNG_FRZ_EN` | 0 | `1` gives signal quality 0 to a range finder that repeats its reading for 10 samples or over 1 m of height change |

The airframe `4027_indro_endurance` sets `EKF2_RNG_ID1` to 124, the ARK Flow MR, and `EKF2_RNG_ID2` to 32, the Ainstein US-D1 radar altimeter.

| Case | Behaviour |
|---|---|
| All three ids at `0` | Every downward range finder, in uORB instance order |
| A node id in any of them | The listed range finders only, in the order of the three ids |
| No sample from the range finder in use for 0.2 s | The next one takes over |
| Signal quality 0, or a reading outside its limits | The next one with a usable reading takes over: at once when its readings have been usable for 1 s, otherwise 1 s after the last change at the earliest. With no other usable one, the one in use stays |
| The estimator rejects its readings for 2 s without a break, counted from 1 s after it was chosen, and another listed one has a usable reading | That one takes over, and for 10 s this one is used only when no other has a usable reading |
| A range finder earlier in the order returns | It takes its place again after 1 s of usable readings, and after its 10 s when the estimator rejected it |

The uXRCE-DDS client publishes each range finder on the topic of its place, whichever one the estimator uses.

| Topic | Range finder |
|---|---|
| `/fmu/out/distance_sensor` | `EKF2_RNG_ID1`; uORB instance 0 with no id set |
| `/fmu/out/distance_sensor_1` | `EKF2_RNG_ID2`; uORB instance 1 with no id set |
| `/fmu/out/distance_sensor_2` | `EKF2_RNG_ID3`; uORB instance 2 with no id set |
| `/fmu/out/distance_sensor_3` | uORB instance 3 with no id set |

- A range finder that is not listed is published on the first topic with a suffix that no id holds.
- A topic with a suffix is created when a range finder first publishes on it.
- A range finder that is not on DroneCAN has no node id and cannot be listed.

| Subject | Place |
|---|---|
| Choice of range finder | `src/lib/range_select/RankedChoice.hpp`, called in `src/modules/ekf2/EKF2.cpp` |
| Frozen reading | `src/lib/range_select/StuckCheck.hpp` |
| Topic of each range finder | `src/lib/range_select/TopicSlots.hpp`, `src/modules/uxrce_dds_client/dds_topics.yaml` |
| Parameters | `src/modules/ekf2/params_range_finder.yaml` |
| Documentation | [Choice of Range Finder](docs/en/advanced_config/tuning_the_ecl_ekf.md#choice-of-range-finder), [DDS Topics YAML](docs/en/middleware/uxrce_dds.md#dds-topics-yaml) |

## Releases

Release notes and supporting information for PX4 releases can be found on the [Developer Guide](https://docs.px4.io/main/en/releases/).

## Building a PX4 based drone, rover, boat or robot

The [PX4 User Guide](https://docs.px4.io/main/en/) explains how to assemble [supported vehicles](https://docs.px4.io/main/en/airframes/airframe_reference.html) and fly drones with PX4. See the [forum and chat](https://docs.px4.io/main/en/#getting-help) if you need help!


## Changing Code and Contributing

This [Developer Guide](https://docs.px4.io/main/en/development/development.html) is for software developers who want to modify the flight stack and middleware (e.g. to add new flight modes), hardware integrators who want to support new flight controller boards and peripherals, and anyone who wants to get PX4 working on a new (unsupported) airframe/vehicle.

Developers should read the [Guide for Contributions](https://docs.px4.io/main/en/contribute/).
See the [forum and chat](https://docs.px4.io/main/en/#getting-help) if you need help!


## Weekly Dev Call

The PX4 Dev Team syncs up on a [weekly dev call](https://docs.px4.io/main/en/contribute/).

> **Note** The dev call is open to all interested developers (not just the core dev team). This is a great opportunity to meet the team and contribute to the ongoing development of the platform. It includes a QA session for newcomers. All regular calls are listed in the [Dronecode calendar](https://www.dronecode.org/calendar/).


## Maintenance Team

See the latest list of maintainers on [MAINTAINERS](MAINTAINERS.md) file at the root of the project.

For the latest stats on contributors please see the latest stats for the Dronecode ecosystem in our project dashboard under [LFX Insights](https://insights.lfx.linuxfoundation.org/foundation/dronecode). For information on how to update your profile and affiliations please see the following support link on how to [Complete Your LFX Profile](https://docs.linuxfoundation.org/lfx/my-profile/complete-your-lfx-profile). Dronecode publishes a yearly snapshot of contributions and achievements on its [website under the Reports section](https://dronecode.org).

## Supported Hardware

For the most up to date information, please visit [PX4 User Guide > Autopilot Hardware](https://docs.px4.io/main/en/flight_controller/).

## Project Governance

The PX4 Autopilot project including all of its trademarks is hosted under [Dronecode](https://www.dronecode.org/), part of the Linux Foundation.

<a href="https://www.dronecode.org/" style="padding:20px" ><img src="https://dronecode.org/wp-content/uploads/sites/24/2020/08/dronecode_logo_default-1.png" alt="Dronecode Logo" width="110px"/></a>
<div style="padding:10px">&nbsp;</div>
