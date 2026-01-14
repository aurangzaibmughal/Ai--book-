---
id: faqs
title: "FAQs: ROS 2 Workspace & Build System"
sidebar_label: "FAQs"
sidebar_position: 7
---

# Frequently Asked Questions: ROS 2 Workspace & Build System

## Workspace Setup

### Q: What is a ROS 2 workspace?

A: A ROS 2 workspace is a directory structure that organizes your packages and build artifacts. It consists of four main directories: `src/` (source code), `build/` (intermediate build files), `install/` (installed packages), and `log/` (build logs). Only the `src/` directory should be committed to version control.

### Q: Do I need to create a workspace for every project?

A: Not necessarily. You can have multiple packages in a single workspace. Create separate workspaces when you need different ROS 2 distributions, want to isolate projects, or need different dependency versions. For most development, one workspace with multiple packages is sufficient.

### Q: Can I have multiple workspaces on the same system?

A: Yes, you can have as many workspaces as you need. Each workspace is independent. You control which workspace is active by sourcing its `install/setup.bash` file. This is useful for working on different projects or testing different configurations.

### Q: What's the difference between underlay and overlay workspaces?

A: An underlay is the base ROS 2 installation (typically `/opt/ros/humble/`) that provides system packages. An overlay is your development workspace that extends the underlay. When you source both, the overlay takes precedence, allowing you to modify or add packages without changing the base installation.

### Q: How do I switch between workspaces?

A: Open a new terminal and source the desired workspace's setup file. Each terminal session maintains its own environment. To switch in the same terminal, source the new workspace's `install/setup.bash` file. The most recently sourced workspace takes precedence.

## Building and Compilation

### Q: What is colcon and why do we use it?

A: colcon (collective construction) is the ROS 2 build tool that replaces catkin from ROS 1. It supports multiple build systems (CMake, Python setuptools), provides better isolation between packages, enables parallel builds, and works with various programming languages. It's designed to be more flexible and efficient than catkin.

### Q: How long does a typical build take?

A: Build time varies based on workspace size, package complexity, and hardware. A single Python package builds in seconds. A C++ package might take 30 seconds to several minutes. A large workspace with 50+ packages could take 10-30 minutes on first build. Subsequent builds are faster (incremental compilation).

### Q: Do I need to rebuild after every code change?

A: For Python packages built with `--symlink-install`, no rebuild is needed for code changes. For C++ packages, yes, you must rebuild after any source code change. Launch files, configuration files, and other data files may or may not require rebuilding depending on how they're installed.

### Q: What does `--symlink-install` do?

A: The `--symlink-install` option creates symbolic links to Python source files instead of copying them to the install space. This means Python code changes take effect immediately without rebuilding. It's essential for efficient Python development but doesn't affect C++ packages.

### Q: Can I build just one package instead of the entire workspace?

A: Yes, use `colcon build --packages-select package_name` to build only the specified package. Use `colcon build --packages-up-to package_name` to build the package and all its dependencies. This is much faster than rebuilding everything.

### Q: What's the difference between `build/` and `install/` directories?

A: The `build/` directory contains intermediate build artifacts (CMake cache, object files, compilation outputs). The `install/` directory contains the final installed packages ready to use (executables, libraries, launch files). You source the `install/` directory, not the `build/` directory.

### Q: Why do I get "CMake Error: Could not find package" during build?

A: This means a required dependency is not installed. Install it with `sudo apt install ros-humble-package-name` (replace `humble` with your ROS 2 distribution and use hyphens in package names). Also ensure you've sourced the ROS 2 installation before building.

### Q: How do I clean my workspace?

A: Delete the `build/`, `install/`, and `log/` directories with `rm -rf build install log`, then rebuild with `colcon build`. This is useful when you have build errors or want a fresh start. Never delete the `src/` directory as it contains your source code.

### Q: Can I build with multiple CPU cores?

A: Yes, use `colcon build --parallel-workers N` where N is the number of cores. Use `colcon build --parallel-workers $(nproc)` to automatically use all available cores. This significantly speeds up builds for workspaces with multiple packages.

### Q: What does "colcon build" do exactly?

A: colcon build performs several steps: (1) discovers packages in `src/`, (2) determines build order based on dependencies, (3) configures each package (runs CMake or setup.py), (4) compiles source code, (5) installs files to `install/`, and (6) generates setup files for sourcing.

## Package Management

### Q: How do I create a new package?

A: Use `ros2 pkg create --build-type ament_python package_name` for Python packages or `ros2 pkg create --build-type ament_cmake package_name` for C++ packages. Add `--dependencies dep1 dep2` to automatically add dependencies to package.xml.

### Q: What's the difference between ament_cmake and ament_python?

A: ament_cmake is the build system for C++ packages, using CMakeLists.txt for configuration. ament_python is for Python packages, using setup.py and setup.cfg. They're both part of the ament build system but handle different languages.

### Q: Can I have both C++ and Python code in one package?

A: Yes, create an ament_cmake package and add Python setup files. This is called a mixed package. The CMakeLists.txt handles C++ compilation and can invoke Python installation. This is more complex but allows tight integration between C++ and Python code.

### Q: What files are required in every package?

A: Every ROS 2 package must have `package.xml` (metadata and dependencies). C++ packages need `CMakeLists.txt`. Python packages need `setup.py`, `setup.cfg`, and a `resource/` directory. All packages should have a README and license file.

### Q: How do I rename a package?

A: Renaming is complex. You must: (1) rename the directory, (2) update `package.xml` name field, (3) update CMakeLists.txt or setup.py project name, (4) update all imports/includes in code, (5) update dependencies in other packages, (6) rebuild workspace. Consider creating a new package instead.

### Q: Can I move a package between workspaces?

A: Yes, simply move or copy the package directory from one workspace's `src/` to another's. Then rebuild the destination workspace. The package is self-contained in its directory. Remember to commit to version control if needed.

### Q: What's the purpose of package.xml?

A: package.xml declares package metadata (name, version, description, maintainer, license) and dependencies. The build system uses it to determine build order and check that dependencies are available. It's required for every ROS 2 package.

## Dependencies

### Q: What's the difference between `<depend>`, `<build_depend>`, and `<exec_depend>`?

A: `<depend>` means the package is needed during both build and runtime (most common). `<build_depend>` means only needed during compilation (e.g., header files). `<exec_depend>` means only needed at runtime (e.g., runtime libraries). Use `<depend>` when in doubt.

### Q: What is `<buildtool_depend>`?

A: `<buildtool_depend>` declares build system tools needed to build the package, such as `ament_cmake` or `ament_python`. This is always required and tells colcon which build system to use.

### Q: How do I find the correct package name for a dependency?

A: Use `ros2 pkg list` to see all available packages. For system packages, the ROS package name often matches the apt package name with underscores instead of hyphens (e.g., `std_msgs` package, `ros-humble-std-msgs` apt package).

### Q: What are test dependencies?

A: Test dependencies (`<test_depend>`) are packages only needed for running tests, such as `pytest`, `ament_lint_auto`, or `ament_cmake_gtest`. They're not required for building or running the package normally, only for `colcon test`.

### Q: Do I need to install dependencies manually?

A: For system packages, yes, use `sudo apt install ros-humble-package-name`. For packages in your workspace, no, colcon automatically builds them in the correct order. Use `rosdep install --from-paths src --ignore-src -r -y` to automatically install all system dependencies.

### Q: What happens if I forget to declare a dependency?

A: If it's a build dependency, the build will fail with "package not found" errors. If it's a runtime dependency, the build succeeds but your node will fail at runtime with import or linking errors. Always declare all dependencies in package.xml.

### Q: Can packages have circular dependencies?

A: No, circular dependencies are not allowed and will cause build failures. If you need shared functionality between packages, create a third package that both depend on, or restructure your code to break the circular dependency.

## Troubleshooting

### Q: Why does `ros2 run` say "Package not found" after building?

A: You forgot to source the workspace. Run `source install/setup.bash` from your workspace root. This adds your packages to the ROS 2 environment. You must source after every build in a new terminal.

### Q: My Python changes aren't taking effect after rebuilding. Why?

A: You likely didn't use `--symlink-install` during the initial build. Rebuild with `colcon build --symlink-install` to create symbolic links. After that, Python changes take effect immediately without rebuilding.

### Q: I get "error: externally-managed-environment" when building. What does this mean?

A: This is a Python 3.11+ protection on some systems. For ROS 2 development, you can use a virtual environment or install packages with `pip install --break-system-packages` (not recommended). The proper solution is to use ROS 2's package management instead of pip.

### Q: Build fails with "No such file or directory" for a file that exists. Why?

A: Common causes: (1) file path is wrong in CMakeLists.txt or setup.py, (2) file permissions are incorrect, (3) file is in build/ or install/ instead of src/, (4) you're in the wrong directory. Check paths are relative to package root.

### Q: How do I see detailed build output?

A: Use `colcon build --event-handlers console_direct+` for verbose output during build. For errors, check `log/latest_build/package_name/stdout_stderr.log` for complete build logs. Use `colcon build --cmake-args -DCMAKE_VERBOSE_MAKEFILE=ON` for even more detail.

### Q: Build succeeds but executable is not found. Why?

A: Check that the executable is installed correctly. For C++, verify `install(TARGETS ...)` in CMakeLists.txt. For Python, verify entry_points in setup.py. Run `ls install/package_name/lib/package_name/` to see if the executable exists.

### Q: I get "multiple packages found" error. What does this mean?

A: You have duplicate package names in your workspace or overlays. Each package must have a unique name. Check `src/` for duplicate directories or packages with the same name in package.xml. Rename one of them.

### Q: Build is very slow. How can I speed it up?

A: Use `--parallel-workers $(nproc)` to build packages in parallel. Use `--packages-select` to build only changed packages. Use `--symlink-install` for Python packages. Consider using ccache for C++ compilation caching. Upgrade hardware (more RAM, faster CPU, SSD).

### Q: What does "ament_package() must be called before install()" mean?

A: In CMakeLists.txt, `ament_package()` must be the last line. Move any `install()` commands before `ament_package()`. This is a common CMake configuration error.

### Q: How do I debug "undefined reference" errors in C++?

A: This means a function is declared but not linked. Check: (1) library is listed in `ament_target_dependencies()`, (2) dependency is in package.xml, (3) header file is included, (4) library is installed on system. Use `ldd` to check library linking.

## Best Practices

### Q: Should I use one workspace or multiple workspaces?

A: Use one workspace for related packages that you develop together. Use separate workspaces for: different ROS 2 distributions, unrelated projects, testing different dependency versions, or when you need isolation. Most developers use 1-3 workspaces.

### Q: What should I add to .gitignore for a ROS 2 workspace?

A: Always ignore `build/`, `install/`, and `log/` directories. These are generated and should never be committed. Only commit the `src/` directory. Example .gitignore:
```
build/
install/
log/
```

### Q: Should I commit package-lock.json or package.xml.lock?

A: ROS 2 doesn't use lock files like npm or pip. The package.xml declares dependencies but doesn't lock versions. For reproducible builds, document the ROS 2 distribution and use Docker or document exact package versions.

### Q: How do I organize a large workspace with many packages?

A: Group related packages in subdirectories under `src/`. For example: `src/perception/`, `src/navigation/`, `src/manipulation/`. colcon automatically discovers packages recursively. Use consistent naming conventions (e.g., `myrobot_perception`, `myrobot_navigation`).

### Q: Should I build with Debug or Release mode?

A: Use Debug mode during development for better error messages and debugging symbols: `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Debug`. Use Release mode for production for better performance: `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release`. Default is Release.

### Q: How often should I rebuild my workspace?

A: For Python with `--symlink-install`, rarely (only when adding new files or changing setup.py). For C++, after every code change. For dependencies, when package.xml changes. For configuration, when CMakeLists.txt changes. Use selective builds to save time.

### Q: Should I source the workspace in .bashrc?

A: For your main development workspace, yes, add `source ~/ros2_ws/install/setup.bash` to `~/.bashrc` for convenience. For multiple workspaces, no, source manually as needed. Always source the ROS 2 installation first in .bashrc.

### Q: What's the recommended workspace directory structure?

A: Standard structure:
```
~/ros2_ws/              # Workspace root
├── src/                # Source code (commit this)
│   ├── package1/
│   ├── package2/
│   └── package3/
├── build/              # Build artifacts (ignore)
├── install/            # Installed packages (ignore)
└── log/                # Build logs (ignore)
```

### Q: How do I share my workspace with others?

A: Commit only the `src/` directory to version control (Git). Include a README with: ROS 2 distribution, system dependencies, build instructions, and how to install dependencies with rosdep. Others clone the repo, run `rosdep install`, and build.

### Q: Should I use colcon or catkin for ROS 2?

A: Always use colcon for ROS 2. catkin is the ROS 1 build tool and is not compatible with ROS 2. colcon is the official and only supported build tool for ROS 2.

## Advanced Topics

### Q: What is workspace chaining?

A: Workspace chaining is sourcing multiple workspaces in sequence, creating a chain of overlays. Each workspace extends the previous one. This is useful for modular development where different teams work on different layers. Source order determines precedence.

### Q: Can I use colcon with non-ROS packages?

A: Yes, colcon is a general-purpose build tool. It can build any CMake or Python project. You don't need ROS 2 to use colcon, though it's designed for ROS 2 workflows.

### Q: What is an isolated build?

A: colcon uses isolated builds by default, meaning each package is built in its own environment. This prevents packages from accidentally depending on each other without declaring dependencies. It's more robust than catkin's merged build space.

### Q: How do I cross-compile for a different architecture?

A: Use colcon with CMake toolchain files: `colcon build --cmake-args -DCMAKE_TOOLCHAIN_FILE=/path/to/toolchain.cmake`. This is advanced and requires setting up cross-compilation tools for your target architecture (e.g., ARM for embedded systems).

### Q: Can I use colcon with Docker?

A: Yes, Docker is excellent for ROS 2 development. Create a Dockerfile that installs ROS 2, copies your workspace, runs `rosdep install`, and builds with colcon. This ensures reproducible builds and easy deployment.

### Q: What is the difference between merged and isolated install?

A: Isolated install (default) installs each package to its own directory (`install/package_name/`). Merged install puts all packages in one directory (`install/`). Isolated is safer and recommended. Use merged only for specific deployment scenarios.

### Q: How do I create a custom colcon extension?

A: colcon is extensible through Python entry points. You can create custom verbs (commands), event handlers, or package discovery mechanisms. See colcon documentation for details. This is advanced and rarely needed.

### Q: Can I use colcon with Bazel or other build systems?

A: colcon supports CMake and Python setuptools natively. Support for other build systems (Bazel, Meson, Cargo) requires custom extensions. For most ROS 2 work, CMake and setuptools are sufficient.

### Q: What is ament and how does it relate to colcon?

A: ament is the ROS 2 build system (successor to catkin). colcon is the build tool that invokes ament. ament provides CMake macros (`ament_cmake`) and Python tools (`ament_python`) that colcon uses to build packages.

### Q: How do I profile build performance?

A: Use `time colcon build` to measure total build time. Use `--event-handlers console_direct+` to see per-package timing. Use `colcon list` to see package count. Use `ccache` statistics for C++ compilation caching. Profile with different `--parallel-workers` values.

## Getting Help

### Q: Where can I find more information about colcon?

A: Official documentation: https://colcon.readthedocs.io/. ROS 2 documentation: https://docs.ros.org/. ROS Discourse: https://discourse.ros.org/. GitHub: https://github.com/colcon.

### Q: How do I report a colcon bug?

A: Report issues on GitHub: https://github.com/colcon/colcon-core/issues. Include: colcon version (`colcon version-check`), ROS 2 distribution, operating system, minimal reproduction steps, and error messages.

### Q: What's the best way to learn colcon?

A: Start with the hands-on lab in this chapter. Practice creating packages, building, and troubleshooting. Read the official documentation. Study existing ROS 2 packages. Join the ROS community on Discourse and ask questions.
