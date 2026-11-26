idf_component_register(
    SRCS "esp32.c" "3dmain.cpp" "fvector2.cpp" "fvector3.cpp" "matrix4.cpp" "texturepoly.cpp" "kbhit.c"
    INCLUDE_DIRS "."
)
target_compile_options(${COMPONENT_LIB} PRIVATE -O3 -funroll-loops -fno-exceptions -fno-rtti -fno-stack-protector -fno-threadsafe-statics -DMMD_NEW)
