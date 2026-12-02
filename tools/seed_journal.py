from pathlib import Path
import argparse

JOURNAL_BASE = 0x08007000
JOURNAL_SIZE = 4096


def line(address, kind, data):
    body = bytes((len(data), address >> 8, address & 0xff, kind)) + data
    return ':' + (body + bytes((-sum(body) & 0xff,))).hex().upper()


def overlay(original, output, image):
    if len(image) != JOURNAL_SIZE:
        raise ValueError('Expected exactly two pages')
    blocks = original.read_text().splitlines()
    eof = next(i for i, item in enumerate(blocks) if item == ':00000001FF')
    target = JOURNAL_BASE >> 16
    address = 0
    for record in blocks[:eof]:
        b = bytes.fromhex(record[1:])
        if b[3] == 4:
            address = int.from_bytes(b[4:6], 'big') << 16
        elif b[3] == 0:
            start = address + int.from_bytes(b[1:3], 'big')
            if start < JOURNAL_BASE+JOURNAL_SIZE and start+b[0] > JOURNAL_BASE:
                raise ValueError('Application overlaps the journal')
    pages = [line(0, 4, target.to_bytes(2, 'big'))]
    for offset in range(0, JOURNAL_SIZE, 16):
        pages.append(line((JOURNAL_BASE+offset)&0xffff, 0, image[offset:offset+16]))
    output.write_text('\n'.join(blocks[:eof]+pages+blocks[eof:])+'\n')


if __name__ == '__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('original',type=Path)
    cli.add_argument('output',type=Path)
    cli.add_argument('--image',type=Path)
    args=cli.parse_args()
    overlay(args.original,args.output,args.image.read_bytes() if args.image else b'\xff'*JOURNAL_SIZE)
