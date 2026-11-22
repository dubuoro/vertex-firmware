// newlib-nano system-call stubs for the toolhead. The firmware has no files or console, so each
// call fails with an error; defining them replaces the library's weak versions, which link with a
// "not implemented" warning on every build (#9).
#include <cerrno>

extern "C" {

int _close(int)
{
    errno = EBADF;
    return -1;
}

int _lseek(int, int, int)
{
    errno = EBADF;
    return -1;
}

int _read(int, char*, int)
{
    errno = EBADF;
    return -1;
}

int _write(int, const char*, int)
{
    errno = EBADF;
    return -1;
}

} // extern "C"
