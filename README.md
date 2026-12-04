![YDLIDAR](doc/images/YDLidar.jpg  "YDLIDAR")

# Table of Contents

1. [Table of Contents](#table-of-contents)
2. [Introduction](#introduction)
    - [Prerequisites](#prerequisites)
    - [Supported Languages](#supported-languages)
3. [YDLidar SDK Communication Protocol](#ydlidar-sdk-communication-protocol)
4. [Architecture](#architecture)
5. [Installation](#installation)
    - [Build options (this fork)](#build-options-this-fork)
6. [Documents](#documents)
7. [Support](#support)
8. [Contact EAI](#contact-eai)

# Introduction

YDLidar SDK is the software development kit designed for all YDLIDAR products. It is developed based on C/C++ following YDLidar SDK Communication Protocol, and provides easy-to-use C/C++, Python, C# style API. With YDLidar SDK, users can quickly connect to YDLidar products and receive Laser scan data.

YDLidar SDK consists of YDLidar SDK communication protocol, YDLidar SDK core, YDLidar SDK API, Linux/windows samples, and Python demo.

Fork
-----
This fork is maintained by [Vishwam Corp](http://www.vishwamcorp.com/) to provide fixes and improvements to the original SDK for own use and for the community.

### Prerequisites
* Linux (the only platform this fork builds and tests; the Windows code from upstream is kept, not built here)
* C++20 compiler with `<format>` (GCC 13 or newer), CMake 3.28 or newer

### Supported Languages
* C / C++
* Python2 on Windows, Python2/Python3 on Linux
* C#

## YDLidar SDK Communication Protocol
YDLidar SDK communication protocol opens to all users. It is the communication protocol between user programs and YDLIDAR products. The protocol consists of control commands and data format. Please refer to the [YDLidar SDK Communication Protocol](doc/YDLidar-SDK-Communication-Protocol.md) for detailed information.

## Architecture

YDLidar SDK provides the implementation of control commands and Laser scan data transmission, as well as the C/C++,Python API. The basic structure of YDLidar SDK is shown as below:

![YDLidar SDK Architecture](doc/images/sdk_architecture.png)

 Serial or network is used for communication between YDLidar SDK and LiDAR sensors. Please refer to the YDLidar SDK Communication Protocol for further information. LaserScan supports Laser Scan Data transmission, while Command handler receives and sends control commands. And the C++ API is based on Command and LaserScan Hander.

The YDLidar LiDAR sensors can be connected to host directly by serial or through the YDLidar Adapter board. YDLidar SDK supports both connection methods. When LiDAR units are connected to host directly by Serial, the host will establish communication with each LiDAR unit individually. And if the LiDAR units connect to host through Adapter board, then the host only communicates with the YDLidar Adapter board while the Adapter Board communicates with each LiDAR unit.

## Installation

* [Build and Install](doc/howto/how_to_build_and_install.md) - This step is required

### Build options (this fork)

Every lidar family has its own driver, and only the drivers switched on are compiled into `libydlidar_sdk.a`. By
default that is the triangle driver alone (X2, X4, S2, G4, Tmini, SCL... and the TG/TX serial TOF). `CYdLidar` answers
a lidar type whose driver is off with an error at `initialize()`: `driver GS (YDLIDAR_DRIVER_GS) is not built into
this SDK`.

| Option | Default | What it builds |
| --- | --- | --- |
| `YDLIDAR_DRIVER_TRIANGLE` | `ON` | `YDlidarDriver` + `TriangleFrameParser` |
| `YDLIDAR_DRIVER_GS` / `_ET` / `_SDM` / `_DTS` / `_TIA` | `OFF` | that driver (GS, network TOF T15, SDM, DTS, TIA) |
| `YDLIDAR_TRANSPORT_TCP` | `OFF` | TCP for the triangle driver (`YDLIDAR_TYPE_TCP`) |
| `YDLIDAR_ALL_DRIVERS` | `OFF` | all of the above, to check that every driver still builds |
| `YDLIDAR_FILTERS` | `OFF` (`ON` with the examples) | `src/filters` (`NoiseFilter`, `StrongLightFilter`) |
| `YDLIDAR_SANITIZE` | empty | `address` (with undefined and leak) or `thread` for the SDK and its tests |
| `BUILD_EXAMPLES` | `ON` on its own, `OFF` as a subproject | the example programs |
| `BUILD_TEST` | `OFF` | gtest tests, replay test (`test/data/README.md`) |
| `BUILD_PYTHON` | `OFF` | SWIG python module (`pip install .` turns it on; not tested in this fork) |

Socket code (`core/network`) comes with the TCP transport and the GS, ET and TIA drivers; `core/json` with TIA.
The generated `ydlidar_config.h` says what was built (`YDLIDAR_HAS_GS` and so on, 1 or 0).

Built as a subproject (`add_subdirectory(sdk)`, as the `ydlidar_ros2` ROS package does), the SDK installs nothing and
builds no examples; link the target `ydlidar::sdk`, which carries the include directories:

```cmake
add_subdirectory(sdk)
target_link_libraries(my_node PRIVATE ydlidar::sdk)
```

Every driver must keep building: after a change of the shared code (`core/`, `CYdLidar`), configure once with
`-DYDLIDAR_ALL_DRIVERS=ON -DBUILD_EXAMPLES=ON`.

## Documents
* [LiDAR Dataset](doc/Dataset.md): All you need to know about LiDAR Models.

* [SDK FlowChart](doc/Diagram.md): Development flowchart.

* [YDLIDAR SDK API for Developers](doc/YDLIDAR_SDK_API_for_Developers.md): All you need to know about YDLiDAR-SDK API

* [YDLIDAR SDK Communication Protocol](doc/YDLidar-SDK-Communication-Protocol.md): All you need to know about YDLiDAR-SDK Communication Protocol.

* [HowTo](doc/howto/README.md): Brief technical solutions to common problems that developers face during the installation and use of the YDLidar-SDk

* [Tutorials](doc/Tutorials.md): Quick Tutorials

* [FAQs](doc/FAQs/README.md)

## Support

You can get support from YDLidar with the following methods:
* Send email to support@ydlidar.com with a clear description of your problem and your setup
* Github Issues

## Contact EAI
![Development Path](doc/images/EAI.png)

If you have any extra questions, please feel free to [contact us](http://www.ydlidar.cn/cn/contact)
