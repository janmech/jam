# jam - Max Package
The jam package is a collection of externals for [Cycling '74 Max](https://cycling74.com) to control DMX devices through an ENTTEC USB interface.


## Supported interfaces

* **ENTTEC DMX USB Pro.** The interface keeps sending the last DMX frame on its own and can also receive DMX. Recommended firmware version: 1.44
* **ENTTEC Open DMX USB.** The interface has no processor or memory of its own: the objects send the DMX frames continuously at an adjustable refresh rate.

## Externals

* `jam.dmxusbpro` - Connect to the ENTTEC DMX USB Pro interface. Control DMX data with lists.
* `jam.dmxusbpro~` - Connect to the ENTTEC DMX USB Pro interface. Control DMX data with signals.
* `jam.opendmxusb` - Connect to the ENTTEC Open DMX USB interface. Control DMX data with lists.
* `jam.opendmxusb~` - Connect to the ENTTEC Open DMX USB interface. Control DMX data with signals.

The extension `jam.dmxdevice.manager` (in the `extensions` folder of the package) manages the serial ports shared by all objects. It is loaded by Max at startup and is required by all externals.

The help patchers and the overview patcher `jam_overview.maxpat` (the package's home patcher, opened with *Launch* in the Max Package Manager) show how to use the objects.

## Installing
Download the [latest release](https://github.com/janmech/jam/releases/), unzip it and copy the folder to the Max `Packages` folder. Restart Max.

## System Requirements
Max: 9.0 or higher

macOS: 12.0 or higher (Intel and Apple Silicon)

Windows: unsupported

## Contributors / Acknowledgements

The jam package is created with the [Min-DevKit](http://cycling74.github.io/min-devkit/) of Cycling '74 and published under the MIT License (see `License.md`).


-----------------------------

# How to build the project from scratch

Requirements: Xcode and CMake 3.19 or higher.

**1.** Clone the repository including its submodules (`min-api` and `min-lib`):

``git clone --recursive https://github.com/janmech/jam.git``

If the repository was cloned without `--recursive`, get the submodules with ``git submodule update --init --recursive``

**2.** cd into the project folder and create the 'build' directory:

``cd jam``

``mkdir build``

**3.** ``cd build`` and generate the Xcode project:

``cmake -G Xcode ..``

**4.** Open ``build/jam.xcodeproj`` in Xcode and build the target *ALL_BUILD*. The externals are written to the `externals` folder of the package, the extension to the `extensions` folder.

No manual configuration of the targets is needed: the `CMakeLists.txt` files set up everything, including the linked frameworks.
