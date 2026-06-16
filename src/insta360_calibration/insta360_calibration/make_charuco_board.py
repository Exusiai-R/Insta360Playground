import argparse
from pathlib import Path

import cv2

from .common import create_charuco_board


def main():
    parser = argparse.ArgumentParser(description="Generate a printable Charuco board image.")
    parser.add_argument("--output", default="charuco_board.png")
    parser.add_argument("--squares-x", type=int, default=7)
    parser.add_argument("--squares-y", type=int, default=10)
    parser.add_argument("--square-length", type=float, default=0.04, help="Square length in meters, used for metadata only.")
    parser.add_argument("--marker-length", type=float, default=0.03, help="Marker length in meters, used for metadata only.")
    parser.add_argument("--dictionary", default="DICT_5X5_100")
    parser.add_argument("--width-px", type=int, default=2480)
    parser.add_argument("--height-px", type=int, default=3508)
    parser.add_argument("--margin-px", type=int, default=120)
    args = parser.parse_args()

    board = create_charuco_board(
        args.squares_x,
        args.squares_y,
        args.square_length,
        args.marker_length,
        args.dictionary,
    )
    image = board.draw((args.width_px, args.height_px), marginSize=args.margin_px)
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(output), image):
        raise RuntimeError(f"failed to write {output}")
    print(f"Wrote {output}")
    print(f"squares_x={args.squares_x} squares_y={args.squares_y}")
    print(f"square_length={args.square_length} marker_length={args.marker_length} dictionary={args.dictionary}")


if __name__ == "__main__":
    main()
