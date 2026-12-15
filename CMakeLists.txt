cmake_minimum_required(VERSION 3.15...3.26)

project(tinympc_matlab_mex)

find_package(Matlab REQUIRED)
add_subdirectory(tinympc/TinyMPC tinympc_build EXCLUDE_FROM_ALL)

matlab_add_mex(NAME tinympc_matlab SRC src/bindings.cpp LINK_TO tinympcstatic)
target_compile_features(tinympc_matlab PRIVATE cxx_std_17)
