/*
 * Copyright (c) 2021, Agilex Robotics
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 *    list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "limo_fire_base/serial_port.h"
#include <fcntl.h>
#include <sys/file.h>

namespace AgileX {

int SerialPort::openPort() {
    struct termios termios_opt;
    const char* addr = path_.c_str();
    fd_ = open(addr, O_RDWR | O_NOCTTY| O_NDELAY);

    if (fd_ == -1)
        return -1;

    // 섀시 포트는 드라이버 하나만 연다(CLAUDE.md). 2026-11-27 실물: launch 를 끄지 않고 한 번 더 띄워 두 드라이버가 같은 포트를 읽어
    // 프레임 체크섬이 계속 깨졌다. 이 드라이버끼리는 flock 으로 막는다 — 프로세스가 죽으면 저절로 풀려 다시 띄울 때 걸리지 않는다.
    // (커널 전용 열기 TIOCEXCL 은 가짜 포트 시험에서 닫은 뒤에도 남아 다시 열지 못해 쓰지 않음. 대시보드 limo_base 처럼 flock 을 안 쓰는 프로그램은 못 막음)
    if (flock(fd_, LOCK_EX | LOCK_NB) != 0) {
        close(fd_);
        fd_ = -1;
        return -2;
    }

    if ((fcntl(fd_, F_SETFL, 0)) < 0) {
        return -1;
    }
    if (tcgetattr(fd_, &termios_opt) != 0) {
        return -1;
    }

    cfmakeraw(&termios_opt);
    //set speed
    cfsetispeed(&termios_opt, baudrate_);
    cfsetospeed(&termios_opt, baudrate_);

    //set databits
    termios_opt.c_cflag |= (CLOCAL|CREAD);
    termios_opt.c_cflag &= ~CSIZE;
    termios_opt.c_cflag |= CS8;

    //set parity
    termios_opt.c_cflag &= ~PARENB;
    termios_opt.c_iflag &= ~INPCK;

    //set stopbits
    termios_opt.c_cflag &= ~CSTOPB;
    termios_opt.c_cc[VTIME] = 0;
    termios_opt.c_cc[VMIN] = 1;
    tcflush(fd_,TCIFLUSH);

    if (tcsetattr(fd_, TCSANOW, &termios_opt) != 0) {
        return -1;
    }

    return 0;
}

int SerialPort::closePort() {
    if (close(fd_) < 0) {
        return -1;
    }
    else {
        return 0;
    }
}

}
