"""Display the chess position independently of ROS and game execution."""

from PyQt5.QtCore import Qt, pyqtSignal, QRectF
from PyQt5.QtGui import QColor, QPainter, QFont, QPen
from PyQt5.QtWidgets import QWidget

SYMBOLS = dict(zip('KQRBNPkqrbnp', '♔♕♖♗♘♙♚♛♜♝♞♟'))


class ChessBoard(QWidget):
    """Render a FEN position and emit algebraic square names for clicks."""
    square_clicked = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(300, 300)
        self.fen = ''
        self.selected = None
        self.flipped = False
        self.interactive = False
        self.last_move = ''
        self.legal_targets = set()
        self.capture_targets = set()
        self.setObjectName('chess_board')

    def set_position(self,
                     fen,
                     selected=None,
                     flipped=False,
                     last_move='',
                     legal_targets=None,
                     capture_targets=None):

        self.fen = fen
        self.selected = selected
        self.flipped = flipped
        self.last_move = last_move

        self.legal_targets = set(legal_targets or ())
        self.capture_targets = set(capture_targets or ())

        self.update()

    def board_rect(self):
        side = max(8, min(self.width() - 42, self.height() - 42))
        return QRectF((self.width() - side) / 2, (self.height() - side) / 2,
                      side, side)

    def square_centre(self, square):
        """Map algebraic coordinates to the centre of a rendered square in pixels."""
        # Qt rows descend from the top. Chess ranks ascend from White’s side.
        f = ord(square[0]) - 97
        r = int(square[1]) - 1
        col, row = (7 - f, r) if self.flipped else (f, 7 - r)
        rect = self.board_rect()
        s = rect.width() / 8
        return rect.left() + (col + .5) * s, rect.top() + (row + .5) * s

    def mousePressEvent(self, event):
        if not self.interactive: return
        p = event.localPos()
        rect = self.board_rect()
        if not rect.contains(p): return
        col = min(7, int((p.x() - rect.left()) / (rect.width() / 8)))
        row = min(7, int((p.y() - rect.top()) / (rect.height() / 8)))
        f, r = (7 - col, row) if self.flipped else (col, 7 - row)
        self.square_clicked.emit(chr(97 + f) + str(r + 1))

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        rect = self.board_rect()
        size = rect.width() / 8
        pieces = {}
        try:
            for row, text in enumerate(self.fen.split()[0].split('/')):
                col = 0
                for value in text:
                    if value.isdigit(): col += int(value)
                    else:
                        pieces[chr(97 + col) + str(8 - row)] = value
                        col += 1
        except (IndexError, ValueError):
            pass
        p.setFont(QFont('DejaVu Sans', 10))
        for row in range(8):
            for col in range(8):
                f, r = (7 - col, row) if self.flipped else (col, 7 - row)
                square = chr(97 + f) + str(r + 1)
                box = QRectF(rect.left() + col * size,
                             rect.top() + row * size, size, size)
                colour = '#e5e9e5' if (f + r) % 2 else '#4c736c'
                if square == self.selected: colour = '#e6b75a'
                elif self.last_move and square in [
                        self.last_move[:2], self.last_move[2:4]
                ]:
                    colour = '#86b9a3'
                p.fillRect(box, QColor(colour))

                if self.interactive and square in self.legal_targets:

                    p.save()

                    if square in self.capture_targets:

                        p.setBrush(Qt.NoBrush)

                        p.setPen(
                            QPen(QColor('#e74c3c'), max(2.0, size * 0.055)))

                        margin = size * 0.07

                        p.drawRoundedRect(
                            box.adjusted(margin, margin, -margin, -margin),
                            size * 0.12, size * 0.12)

                    else:

                        p.setPen(Qt.NoPen)
                        p.setBrush(QColor('#20a65a'))

                        radius = size * 0.13

                        p.drawEllipse(box.center(), radius, radius)

                    p.restore()
                if square in pieces:
                    font = QFont('DejaVu Sans')
                    font.setPixelSize(int(size * .77))
                    p.setFont(font)
                    symbol = pieces[square]
                    p.setPen(QColor('#101c27'))
                    p.drawText(box, Qt.AlignCenter,
                               SYMBOLS.get(symbol, symbol))
        p.setFont(QFont('DejaVu Sans', 10))
        p.setPen(QColor('#bac8d3'))
        for col in range(8):
            file = chr(97 + (7 - col if self.flipped else col))
            p.drawText(
                QRectF(rect.left() + col * size,
                       rect.bottom() + 2, size, 20), Qt.AlignCenter, file)
        for row in range(8):
            rank = str(row + 1 if self.flipped else 8 - row)
            p.drawText(
                QRectF(rect.left() - 22,
                       rect.top() + row * size, 20, size), Qt.AlignCenter,
                rank)
