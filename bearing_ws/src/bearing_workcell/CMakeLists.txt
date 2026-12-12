cmake_minimum_required(VERSION 3.8)
project(bearing_workcell)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config launch models DESTINATION share/${PROJECT_NAME}
        PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/cell scripts/check_cell DESTINATION lib/${PROJECT_NAME})
ament_package()
