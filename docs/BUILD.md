# Native build notes

The native components target 64-bit Windows and build as `.asi` plugins.

## Last tested toolchain

- Visual Studio 2022 C++ workload;
- x64 Release configuration;
- Windows SDK 10.0.26100.0;
- MSVC platform toolset v145 (used as a command-line override during the
  validated local build).

The inherited project files reference these dependency versions as sibling
directories:

- Eigen 3.3.7;
- OpenCV 3.4.3;
- Boost 1.73.0;
- libzmq 4.3.3;
- cppzmq 4.7.1;
- ScriptHookV import library matching the target GTA version.

They are not vendored in this publication candidate. Configure the environment
variables referenced by the project files (`EIGEN_DIR`, `GTAVisionLib`,
`OpenCV_DIR`, and `GTAV_INSTALL_DIR`) or adjust the Visual Studio property
sheets for local paths.

Before replacing a working plugin:

1. exit GTA, the launcher and all Python clients;
2. back up the deployed plugin;
3. record SHA256 for the old and new binaries;
4. replace only one plugin/variable;
5. verify a clean Story Mode startup before running sensor tests.

The current candidate intentionally does not ship compiled `.asi`, `.dll`,
`.lib` or debugging files. A clean-machine build script remains future work;
until that is validated, treat these notes as maintainer documentation rather
than a one-command binary release process.

