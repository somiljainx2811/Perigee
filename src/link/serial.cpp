#include "link/serial.h"

#include <cstdio>
#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#else
#include <dirent.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#endif

namespace sc::link {

#if defined(_WIN32)
bool SerialPort::Open(const std::string& path, int baud, std::string* err) {
    Close();
    std::string name = path.rfind("\\\\.\\", 0) == 0 ? path : "\\\\.\\" + path;
    HANDLE h = CreateFileA(name.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (h == INVALID_HANDLE_VALUE) { if (err) *err = "cannot open " + path; return false; }
    DCB dcb = {};
    dcb.DCBlength = sizeof(dcb);
    GetCommState(h, &dcb);
    dcb.BaudRate = static_cast<DWORD>(baud);
    dcb.ByteSize = 8; dcb.Parity = NOPARITY; dcb.StopBits = ONESTOPBIT;
    dcb.fOutxCtsFlow = FALSE; dcb.fOutxDsrFlow = FALSE; dcb.fDtrControl = DTR_CONTROL_DISABLE; dcb.fRtsControl = RTS_CONTROL_DISABLE;
    dcb.fOutX = dcb.fInX = FALSE;
    if (!SetCommState(h, &dcb)) { CloseHandle(h); if (err) *err = "SetCommState failed"; return false; }
    COMMTIMEOUTS to = {};
    to.ReadIntervalTimeout = MAXDWORD;   // return immediately with whatever is buffered
    to.WriteTotalTimeoutConstant = 50;
    SetCommTimeouts(h, &to);
    h_ = h;
    return true;
}
void SerialPort::Close() { if (h_) { CloseHandle(static_cast<HANDLE>(h_)); h_ = nullptr; } }
bool SerialPort::IsOpen() const { return h_ != nullptr; }
int SerialPort::Read(uint8_t* buf, int cap) {
    if (!h_) return -1;
    DWORD n = 0;
    if (!ReadFile(static_cast<HANDLE>(h_), buf, static_cast<DWORD>(cap), &n, nullptr)) return -1;
    return static_cast<int>(n);
}
int SerialPort::Write(const uint8_t* buf, int len) {
    if (!h_) return -1;
    DWORD n = 0;
    if (!WriteFile(static_cast<HANDLE>(h_), buf, static_cast<DWORD>(len), &n, nullptr)) return -1;
    return static_cast<int>(n);
}
std::vector<std::string> SerialPort::ListPorts() {
    std::vector<std::string> out;
    char target[256];
    for (int i = 1; i <= 64; ++i) {
        std::string n = "COM" + std::to_string(i);
        if (QueryDosDeviceA(n.c_str(), target, sizeof(target))) out.push_back(n);
    }
    return out;
}
#else
static speed_t BaudConst(int baud) {
    switch (baud) {
        case 115200: return B115200; case 230400: return B230400; case 460800: return B460800; case 921600: return B921600;
        case 57600: return B57600; case 38400: return B38400; case 19200: return B19200; case 9600: return B9600;
#ifdef B1000000
        case 1000000: return B1000000;
#endif
#ifdef B2000000
        case 2000000: return B2000000;
#endif
        default: return B115200;
    }
}
bool SerialPort::Open(const std::string& path, int baud, std::string* err) {
    Close();
    int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) { if (err) *err = std::string("cannot open ") + path + ": " + std::strerror(errno); return false; }
    termios tio;
    if (tcgetattr(fd, &tio) != 0) { ::close(fd); if (err) *err = "tcgetattr failed (not a serial device?)"; return false; }
    cfmakeraw(&tio);
    cfsetispeed(&tio, BaudConst(baud));
    cfsetospeed(&tio, BaudConst(baud));
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
    tio.c_cc[VMIN] = 0; tio.c_cc[VTIME] = 0;
    tcsetattr(fd, TCSANOW, &tio);
    tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    return true;
}
void SerialPort::Close() { if (fd_ >= 0) { ::close(fd_); fd_ = -1; } }
bool SerialPort::IsOpen() const { return fd_ >= 0; }
int SerialPort::Read(uint8_t* buf, int cap) {
    if (fd_ < 0) return -1;
    ssize_t n = ::read(fd_, buf, static_cast<size_t>(cap));
    if (n < 0) return (errno == EAGAIN || errno == EWOULDBLOCK) ? 0 : -1;
    return static_cast<int>(n);
}
int SerialPort::Write(const uint8_t* buf, int len) {
    if (fd_ < 0) return -1;
    int done = 0;
    while (done < len) {
        ssize_t n = ::write(fd_, buf + done, static_cast<size_t>(len - done));
        if (n < 0) { if (errno == EAGAIN) { usleep(200); continue; } return -1; }
        done += static_cast<int>(n);
    }
    return done;
}
std::vector<std::string> SerialPort::ListPorts() {
    std::vector<std::string> out;
    if (DIR* d = opendir("/dev")) {
        while (dirent* e = readdir(d)) {
            std::string n = e->d_name;
            if (n.rfind("ttyUSB", 0) == 0 || n.rfind("ttyACM", 0) == 0 || n.rfind("cu.usb", 0) == 0 || n.rfind("cu.SLAB", 0) == 0) out.push_back("/dev/" + n);
        }
        closedir(d);
    }
    return out;
}
#endif

}  // namespace sc::link
