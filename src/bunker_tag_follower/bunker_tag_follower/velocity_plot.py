"""Live and historical command and feedback plots for the Qt control panel."""
from collections import deque
from math import isfinite

from python_qt_binding.QtCore import QRectF, Qt
from python_qt_binding.QtGui import QColor, QPainter, QPainterPath, QPen
from python_qt_binding.QtWidgets import QWidget


class VelocityPlot(QWidget):
    WINDOW_SECONDS = 10.0
    GAP_SECONDS = 0.5

    def __init__(self, hardware, parent=None):
        super().__init__(parent)
        self.series = {
            'candidate': ('目标', QColor('#0077b6'), deque()),
            'output': ('下发' if hardware else '保护预览', QColor('#c05b00'), deque()),
        }
        if hardware:
            self.series['measured'] = ('实测', QColor('#178049'), deque())
        self.setMinimumSize(340, 300)
        self.now = None
        self.span = self.WINDOW_SECONDS
        self.history = False

    def record(self, source, received, linear, angular):
        if isfinite(linear) and isfinite(angular):
            self.series[source][2].append((received, linear, angular))

    def refresh(self, now):
        self.now = now
        expiry = now - self.WINDOW_SECONDS
        for _, _, samples in self.series.values():
            while samples and samples[0][0] < expiry:
                samples.popleft()
        self.update()

    def show_history(self, samples):
        self.history = True
        for source, elapsed, linear, angular in sorted(samples, key=lambda sample: sample[1]):
            self.record(source, elapsed, linear, angular)
        self.span = max(1.0, max(sample[1] for sample in samples))
        self.now = self.span
        self.update()

    def paintEvent(self, event):
        if self.now is None:
            return
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        height = self.height() / 2
        self.draw_axis(painter, 0, height, 1, '线速度 (m/s)', 0.05)
        self.draw_axis(painter, height, height, 2, '角速度 (rad/s)', 0.1)
        painter.end()

    def draw_axis(self, painter, top, height, index, title, minimum_scale):
        bounds = QRectF(52, top + 52, self.width() - 66, height - 76)
        palette = self.palette()
        painter.setPen(palette.windowText().color())
        painter.drawText(QRectF(4, top, self.width() - 8, 24), Qt.AlignLeft | Qt.AlignVCenter, title)

        column_width = (self.width() - 8) / len(self.series)
        for column, (label, color, samples) in enumerate(self.series.values()):
            value = (f'{samples[-1][index]:.3f}' if samples and
                     (self.history or self.now - samples[-1][0] <= self.GAP_SECONDS) else '—')
            painter.setPen(color)
            painter.drawText(QRectF(4 + column * column_width, top + 24, column_width, 20),
                             Qt.AlignLeft | Qt.AlignVCenter, f'{label} {value}')

        peak = max((abs(sample[index]) for _, _, samples in self.series.values()
                    for sample in samples), default=0.0)
        scale = max(minimum_scale, peak * 1.1)
        painter.fillRect(bounds, palette.base())
        for value in (scale, 0.0, -scale):
            y = bounds.center().y() - value / scale * bounds.height() / 2
            painter.setPen(palette.mid().color())
            painter.drawLine(QRectF(bounds.left(), y, bounds.width(), 0).topLeft(),
                             QRectF(bounds.left(), y, bounds.width(), 0).topRight())
            painter.setPen(palette.windowText().color())
            painter.drawText(QRectF(0, y - 9, 48, 18), Qt.AlignRight | Qt.AlignVCenter,
                             f'{value:.2f}')
        painter.drawText(QRectF(bounds.left(), bounds.bottom(), bounds.width(), 20),
                         Qt.AlignLeft | Qt.AlignVCenter, '0 s' if self.history else f'−{self.span:g} s')
        painter.drawText(QRectF(bounds.left(), bounds.bottom(), bounds.width(), 20),
                         Qt.AlignRight | Qt.AlignVCenter, f'{self.span:.2f} s' if self.history else '现在')

        painter.save()
        painter.setClipRect(bounds)
        for _, color, samples in self.series.values():
            painter.setPen(QPen(color, 2))
            path = QPainterPath()
            previous = None
            for sample in samples:
                received = sample[0]
                x = bounds.right() - (self.now - received) / self.span * bounds.width()
                y = bounds.center().y() - sample[index] / scale * bounds.height() / 2
                if previous is None or received - previous > self.GAP_SECONDS:
                    path.moveTo(x, y)
                else:
                    path.lineTo(x, y)
                previous = received
            painter.drawPath(path)
        painter.restore()
