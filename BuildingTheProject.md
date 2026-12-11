# How to build the project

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
