cmake_minimum_required(VERSION 3.16)
project(ugv_simulation)

find_package(ament_cmake REQUIRED)

# worlds/ holds a GENERATED sdf and its heightmap — see tools/sim/make_forest.py.
# Both are installed because gz resolves the heightmap's file:// URI relative to
# the world, so they have to stay next to each other.
install(DIRECTORY launch worlds urdf config models
        DESTINATION share/${PROJECT_NAME}
        OPTIONAL)

ament_package()
