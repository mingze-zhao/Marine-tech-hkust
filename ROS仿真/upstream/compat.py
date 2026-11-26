"""Compile-only compatibility for the distro OpenCV4 headless Noetic image."""
from pathlib import Path
p=Path('CMakeLists.txt')
s=p.read_text().replace('find_package(OpenCV 3.2 REQUIRED)','find_package(OpenCV 4 REQUIRED)').replace('find_package(Pangolin REQUIRED)','').replace('#        octomap_msgs','        octomap_msgs').replace('set(Eigen3_DIR ${PROJECT_SOURCE_DIR}/Thirdparty/eigen3.3.4)','')
s+='\nadd_dependencies(ORB_DVL2 ${catkin_EXPORTED_TARGETS})\nadd_dependencies(ORB_DVL2_Optmization ${catkin_EXPORTED_TARGETS})\n'
p.write_text(s)
p=Path('Thirdparty/DBoW2/CMakeLists.txt')
s=p.read_text()
s=s[:s.index('set(OpenCV_DIR')]+'find_package(OpenCV 4 REQUIRED)\n'+s[s.index('set(LIBRARY_OUTPUT_PATH'):]
p.write_text(s.replace('-O3 -march=native','-O1'))
p=Path('Thirdparty/g2o/CMakeLists.txt')
p.write_text(p.read_text().replace('set(Eigen3_DIR /home/da/download/eigen/cmake)',''))
# opencv/cv.h combined the C++ umbrella and legacy C types in OpenCV 3
p=Path('include/ORBextractor.h')
p.write_text(p.read_text().replace('#include <opencv/cv.h>', '#include <opencv2/opencv.hpp>\n#include <opencv2/core/core_c.h>\n#include <opencv2/imgproc/types_c.h>\n#include <opencv2/imgcodecs/legacy/constants_c.h>'))
