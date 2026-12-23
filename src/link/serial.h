// serial.h - minimal cross-platform serial port (Windows COM / Linux & macOS termios), non-blocking reads.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace sc::link {

class SerialPort {
public:
    ~SerialPort() { Close(); }
    bool Open(const std::string& path, int baud, std::string* err = nullptr);
    void Close();
    bool IsOpen() const;
    int Read(uint8_t* buf, int cap);              // returns bytes read (0 if none), -1 on error
    int Write(const uint8_t* buf, int n);
    static std::vector<std::string> ListPorts();  // likely USB-serial devices

private:
#if defined(_WIN32)
    void* h_ = nullptr;
#else
    int fd_ = -1;
#endif
};

}  // namespace sc::link
