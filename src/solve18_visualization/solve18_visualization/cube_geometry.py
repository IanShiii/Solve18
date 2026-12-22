"""Map row-major URFDLB facelets to the display cube, with +X right, +Y back, +Z up."""

from collections import Counter
from collections.abc import Iterator

from solve18_core.moves import FACE_AREA, FACES, POSITIONS, SIZE


def facelets(state: str, *, preview=False) -> Iterator[tuple[str, tuple[float, ...], int]]:
    """Yield sticker identity, center in grid units and thickness axis in input order."""
    if len(state) != len(POSITIONS) or Counter(state) != dict.fromkeys(FACES, FACE_AREA):
        raise ValueError('Expected 150 facelets with 25 each of U, R, F, D, L and B.')
    # Three- and four-layer turns can move the fixed centers in the display frame.
    if not preview and state[FACE_AREA // 2::FACE_AREA] != FACES:
        raise ValueError('Expected fixed centers in URFDLB order.')

    for color, center in zip(state, POSITIONS):
        axis = next(i for i, value in enumerate(center) if abs(value) == SIZE / 2)
        yield color, center, axis
