"""Permute 5x5 facelets in a fixed frame with +X right, +Y back and +Z up."""

from dataclasses import dataclass
from functools import cache
import re

FACES = 'URFDLB'
SIZE = 5
FACE_AREA = SIZE ** 2
NORMALS = {
    'U': (0, 0, 1), 'R': (1, 0, 0), 'F': (0, -1, 0),
    'D': (0, 0, -1), 'L': (-1, 0, 0), 'B': (0, 1, 0),
}
# Neighbors at the top and right of each face when viewed from outside.
EDGES = {'U': 'BR', 'R': 'UB', 'F': 'UR', 'D': 'FR', 'L': 'UF', 'B': 'UL'}


def _positions():
    middle = SIZE // 2
    for index in range(len(FACES) * FACE_AREA):
        face_index, offset = divmod(index, FACE_AREA)
        row, column = divmod(offset, SIZE)
        face = FACES[face_index]
        top, right = EDGES[face]
        normal = NORMALS[face]
        center = tuple(
            n * SIZE / 2 + up * (middle - row) + across * (column - middle)
            for n, up, across in zip(normal, NORMALS[top], NORMALS[right])
        )
        yield center


POSITIONS = tuple(_positions())
_INDEX = {position: index for index, position in enumerate(POSITIONS)}


@dataclass(frozen=True)
class Turn:
    """Signed right-handed rotation about a coordinate axis."""

    axis: int
    side: int
    layers: int
    quarter_turns: int

    def includes(self, position) -> bool:
        """Check if a sticker belongs to the moving layers."""
        return position[self.axis] * self.side > SIZE / 2 - self.layers


@cache
def parse_move(token: str) -> Turn:
    """Parse outer or wide turns, including primes and half turns."""
    match = re.fullmatch(r"([234]?)([URFDLB])(w?)(['2]?)", token)
    if not match or (match[1] and not match[3]):
        raise ValueError(f'Unsupported move: {token}')
    prefix, face, wide, suffix = match.groups()
    layers = int(prefix or 2) if wide else 1
    normal = NORMALS[face]
    axis = next(i for i, component in enumerate(normal) if component)
    side = normal[axis]
    return Turn(axis, side, layers, {'': -1, "'": 1, '2': -2}[suffix] * side)


@cache
def move_permutation(token: str) -> tuple[int, ...]:
    """Return the source sticker index for each destination of a Singmaster turn."""
    turn = parse_move(token)
    axis = turn.axis
    a, b = (axis + 1) % 3, (axis + 2) % 3
    sources = []
    for position in POSITIONS:
        source = list(position)
        if turn.includes(position):
            for _ in range(-turn.quarter_turns % 4):
                source[a], source[b] = -source[b], source[a]
        sources.append(_INDEX[tuple(source)])
    return tuple(sources)


def apply_move(state: str, token: str) -> str:
    """Apply one move to a URFDLB state, preserving the original reference frame."""
    if len(state) != len(POSITIONS):
        raise ValueError('Expected 150 facelets.')
    return ''.join(state[i] for i in move_permutation(token))
