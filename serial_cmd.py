#!/usr/bin/env python3
"""CP2102 시리얼 포트로 텍스트 명령("1001", "x" 등)을 전송한다.

사용 예:
    ./serial_cmd.py 1001          # 한 번 전송
    ./serial_cmd.py x
    ./serial_cmd.py               # 대화형 모드 (입력한 줄을 전송, q 로 종료)
    ./serial_cmd.py 1001 -b 9600 --eol none
"""
import argparse
import sys
import time

import serial

# ttyUSB 번호가 바뀌어도 유지되는 경로
DEFAULT_PORT = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'
EOLS = {'lf': '\n', 'crlf': '\r\n', 'cr': '\r', 'none': ''}


def send(ser, text, eol, wait):
    ser.write((text + eol).encode('ascii'))
    ser.flush()
    print(f'>> {text!r}')
    if wait > 0:
        time.sleep(wait)
        reply = ser.read(ser.in_waiting or 0)
        if reply:
            print(f'<< {reply.decode(errors="replace")!r}')


def main():
    p = argparse.ArgumentParser(description='시리얼 텍스트 명령 전송')
    p.add_argument('command', nargs='?', help='전송할 텍스트 (생략 시 대화형 모드)')
    p.add_argument('-p', '--port', default=DEFAULT_PORT)
    p.add_argument('-b', '--baud', type=int, default=115200)
    p.add_argument('--eol', choices=EOLS, default='lf', help='줄끝 문자 (기본: lf)')
    p.add_argument('--wait', type=float, default=0.2, help='응답 대기 시간(초), 0이면 읽지 않음')
    args = p.parse_args()

    eol = EOLS[args.eol]
    with serial.Serial(args.port, args.baud, timeout=0.1) as ser:
        if args.command is not None:
            send(ser, args.command, eol, args.wait)
            return

        print(f'{args.port} @ {args.baud} 연결됨. 명령 입력 (q: 종료)')
        for line in sys.stdin:
            line = line.strip()
            if line == 'q':
                break
            if line:
                send(ser, line, eol, args.wait)


if __name__ == '__main__':
    main()
