# cl_preview：只采集、只看画面。不编跟踪、地图、网络和模型。
# 采集实现仍用 Camera/ 里原来的文件，这里只是单独链接成一个小程序。
# 生成：mkdir -p build_cl_preview && cd build_cl_preview && qmake ../cl_preview.pro && make -j8

QT += core gui widgets network
TARGET = cl_preview
TEMPLATE = app
CONFIG += c++14

SOURCES += \
    apps/cl_preview/main.cpp \
    Camera/capture_only.cpp \
    Camera/xdma.cpp \
    Camera/xdma_app.cpp \
    Camera/kfifo.cpp \
    Tool/CaptureFpsMeter.cpp

INCLUDEPATH += $$PWD $$PWD/Camera /usr/include/opencv4

LIBS += /usr/lib/aarch64-linux-gnu/libopencv_imgproc.so \
        /usr/lib/aarch64-linux-gnu/libopencv_core.so \
        -pthread

SOURCES += Tool/GlobalParameter.cpp
