# How the packaged Windows build was made

Cross-compiled on Ubuntu with mingw-w64 from this source, upstream Dethrace commit 776c14c plus the gearbox mod.

1. libusb v1.0.30: `./configure --host=x86_64-w64-mingw32 --enable-shared --disable-static`
2. SDL release-3.4.22: `cmake -DSDL_HIDAPI_LIBUSB=ON -DSDL_HIDAPI_LIBUSB_SHARED=ON` with the libusb above on the pkg-config path
3. Dethrace: `cmake -DDETHRACE_PLATFORM_SDL2=OFF -DDETHRACE_PLATFORM_SDL3=ON -DCMAKE_EXE_LINKER_FLAGS="-static-libgcc -static"`

SDL source: https://github.com/libsdl-org/SDL  libusb source: https://github.com/libusb/libusb
