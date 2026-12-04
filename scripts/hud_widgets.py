"""Componentes visuais customizados para a interface Liquid Crystal HUD."""

import math
from PyQt5.QtCore import Qt, QByteArray, QRectF, QPointF
from PyQt5.QtGui import (
    QColor,
    QConicalGradient,
    QIcon,
    QLinearGradient,
    QPainter,
    QPainterPath,
    QPen,
    QPixmap,
    QRadialGradient,
)
from PyQt5.QtSvg import QSvgRenderer
from PyQt5.QtWidgets import QFrame, QWidget


SVG_ICONS = {
    'brand': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="1.8"
             stroke-linecap="round" stroke-linejoin="round">
          <polygon points="12 2 20.5 7 20.5 17 12 22 3.5 17 3.5 7 12 2"/>
          <circle cx="12" cy="12" r="3.2"/>
          <line x1="12" y1="2" x2="12" y2="8.8"/>
          <line x1="20.5" y1="17" x2="14.8" y2="13.6"/>
          <line x1="3.5" y1="17" x2="9.2" y2="13.6"/>
        </svg>
    """,
    'auto': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="1.8"
             stroke-linecap="round" stroke-linejoin="round">
          <rect x="5" y="5" width="14" height="14" rx="3"/>
          <rect x="9" y="9" width="6" height="6" rx="1"/>
          <path d="M9 2v3M15 2v3M9 19v3M15 19v3M2 9h3M2 15h3M19 9h3M19 15h3"/>
        </svg>
    """,
    'manual': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="1.8"
             stroke-linecap="round" stroke-linejoin="round">
          <circle cx="12" cy="12" r="9"/>
          <circle cx="12" cy="12" r="2.5"/>
          <path d="M12 3v4M12 17v4M3 12h4M17 12h4"/>
        </svg>
    """,
    'estop': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="1.9"
             stroke-linecap="round" stroke-linejoin="round">
          <polygon points="7.86 2 16.14 2 22 7.86 22 16.14 16.14 22 7.86 22 2 16.14 2 7.86 7.86 2"/>
          <rect x="9" y="9" width="6" height="6" rx="1" fill="{color}" stroke="none"/>
        </svg>
    """,
    'gamepad': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="1.8"
             stroke-linecap="round" stroke-linejoin="round">
          <path d="M7 6h10c3 0 4 3 5 10 0 3-2 4-4 2l-3-3H9l-3 3c-2 2-4 1-4-2 1-7 2-10 5-10z"/>
          <path d="M6 10h4m-2-2v4m7-2h.2m2 2h.2"/>
        </svg>
    """,
    'navigate': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="1.9"
             stroke-linecap="round" stroke-linejoin="round">
          <polygon points="3 11 22 2 13 21 11 13 3 11"/>
        </svg>
    """,
    'cancel': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="1.9"
             stroke-linecap="round" stroke-linejoin="round">
          <circle cx="12" cy="12" r="9"/>
          <line x1="15" y1="9" x2="9" y2="15"/>
          <line x1="9" y1="9" x2="15" y2="15"/>
        </svg>
    """,
    'dock': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="1.9"
             stroke-linecap="round" stroke-linejoin="round">
          <circle cx="12" cy="12" r="8"/>
          <circle cx="12" cy="12" r="2.5"/>
          <line x1="12" y1="2" x2="12" y2="6"/>
          <line x1="12" y1="18" x2="12" y2="22"/>
          <line x1="2" y1="12" x2="6" y2="12"/>
          <line x1="18" y1="12" x2="22" y2="12"/>
        </svg>
    """,
    'arrow_up': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="2.2"
             stroke-linecap="round" stroke-linejoin="round">
          <polyline points="18 15 12 9 6 15"/>
        </svg>
    """,
    'arrow_down': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="2.2"
             stroke-linecap="round" stroke-linejoin="round">
          <polyline points="6 9 12 15 18 9"/>
        </svg>
    """,
    'arrow_left': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="2.2"
             stroke-linecap="round" stroke-linejoin="round">
          <polyline points="15 18 9 12 15 6"/>
        </svg>
    """,
    'arrow_right': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="2.2"
             stroke-linecap="round" stroke-linejoin="round">
          <polyline points="9 18 15 12 9 6"/>
        </svg>
    """,
    'stop_square': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="2.0"
             stroke-linecap="round" stroke-linejoin="round">
          <rect x="7" y="7" width="10" height="10" rx="2" fill="{color}" fill-opacity="0.25"/>
        </svg>
    """,
    'map': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="1.8"
             stroke-linecap="round" stroke-linejoin="round">
          <polygon points="1 6 1 22 8 18 16 22 23 18 23 2 16 6 8 2 1 6"/>
          <line x1="8" y1="2" x2="8" y2="18"/>
          <line x1="16" y1="6" x2="16" y2="22"/>
        </svg>
    """,
    'camera': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="1.8"
             stroke-linecap="round" stroke-linejoin="round">
          <path d="M23 19a2 2 0 0 1-2 2H3a2 2 0 0 1-2-2V8a2 2 0 0 1 2-2h4l2-3h6l2 3h4a2 2 0 0 1 2 2z"/>
          <circle cx="12" cy="13" r="4"/>
        </svg>
    """,
    'telemetry': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="1.8"
             stroke-linecap="round" stroke-linejoin="round">
          <polyline points="22 12 18 12 15 21 9 3 6 12 2 12"/>
        </svg>
    """,
    'terminal': """
        <svg viewBox="0 0 24 24" fill="none" stroke="{color}" stroke-width="1.8"
             stroke-linecap="round" stroke-linejoin="round">
          <polyline points="4 17 10 11 4 5"/>
          <line x1="12" y1="19" x2="20" y2="19"/>
        </svg>
    """,
}


def make_svg_pixmap(name, color='#E2E8F0', size=18):
    """Renderiza um ícone SVG vetorial em um QPixmap nítido."""
    template = SVG_ICONS[name]
    svg_data = template.format(color=color).encode('utf-8')
    renderer = QSvgRenderer(QByteArray(svg_data))
    pixmap = QPixmap(size, size)
    pixmap.fill(Qt.transparent)
    painter = QPainter(pixmap)
    painter.setRenderHint(QPainter.Antialiasing)
    renderer.render(painter)
    painter.end()
    return pixmap


def make_svg_icon(name, color='#E2E8F0', size=18):
    """Retorna um QIcon a partir dos ícones SVG embutidos."""
    return QIcon(make_svg_pixmap(name, color=color, size=size))


class AmbientCanvas(QWidget):
    """Fundo principal com iluminação ambiente sutil estilo VisionOS / macOS."""

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        rect = QRectF(self.rect())
        base = QLinearGradient(rect.topLeft(), rect.bottomRight())
        base.setColorAt(0.0, QColor('#060911'))
        base.setColorAt(0.55, QColor('#080C15'))
        base.setColorAt(1.0, QColor('#0A101C'))
        painter.fillRect(rect, base)

        # Iluminação ambiente fria extremamente sutil
        top_glow = QRadialGradient(
            QPointF(rect.width() * 0.22, rect.height() * 0.12),
            max(rect.width(), rect.height()) * 0.55,
        )
        top_glow.setColorAt(0.0, QColor(56, 189, 248, 22))
        top_glow.setColorAt(0.5, QColor(14, 165, 233, 8))
        top_glow.setColorAt(1.0, QColor(8, 11, 18, 0))
        painter.fillRect(rect, top_glow)

        bottom_glow = QRadialGradient(
            QPointF(rect.width() * 0.85, rect.height() * 0.85),
            max(rect.width(), rect.height()) * 0.50,
        )
        bottom_glow.setColorAt(0.0, QColor(59, 130, 246, 18))
        bottom_glow.setColorAt(1.0, QColor(8, 11, 18, 0))
        painter.fillRect(rect, bottom_glow)


class LiquidGlassPanel(QFrame):
    """Painel translúcido com reflexo especular superior (Liquid Glass)."""

    def __init__(self, variant='surface', radius=14, parent=None):
        super().__init__(parent)
        self.variant = variant
        self.radius = radius
        self.setAttribute(Qt.WA_TranslucentBackground, True)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        rect = QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5)
        path = QPainterPath()
        path.addRoundedRect(rect, self.radius, self.radius)

        # Preenchimento em vidro translúcido com profundidade
        fill = QLinearGradient(rect.topLeft(), rect.bottomLeft())
        if self.variant == 'hero':
            fill.setColorAt(0.0, QColor(22, 32, 49, 205))
            fill.setColorAt(1.0, QColor(13, 19, 31, 225))
            border_color = QColor(56, 189, 248, 56)
            sheen_alpha = 46
        elif self.variant == 'header':
            fill.setColorAt(0.0, QColor(20, 29, 45, 215))
            fill.setColorAt(1.0, QColor(13, 19, 30, 230))
            border_color = QColor(148, 163, 184, 42)
            sheen_alpha = 40
        elif self.variant == 'footer':
            fill.setColorAt(0.0, QColor(15, 22, 35, 210))
            fill.setColorAt(1.0, QColor(10, 15, 25, 225))
            border_color = QColor(148, 163, 184, 30)
            sheen_alpha = 24
        else:
            fill.setColorAt(0.0, QColor(19, 28, 43, 198))
            fill.setColorAt(1.0, QColor(12, 18, 29, 218))
            border_color = QColor(148, 163, 184, 38)
            sheen_alpha = 34

        painter.fillPath(path, fill)

        # Reflexo superior sutil (highlight especular característico de vidro)
        painter.save()
        painter.setClipPath(path)
        sheen = QLinearGradient(rect.topLeft(), QPointF(rect.left(), rect.top() + 36))
        sheen.setColorAt(0.0, QColor(255, 255, 255, 14))
        sheen.setColorAt(1.0, QColor(255, 255, 255, 0))
        painter.fillRect(QRectF(rect.left(), rect.top(), rect.width(), 36), sheen)

        top_rim = QLinearGradient(rect.topLeft(), rect.topRight())
        top_rim.setColorAt(0.0, QColor(255, 255, 255, 8))
        top_rim.setColorAt(0.25, QColor(255, 255, 255, sheen_alpha))
        top_rim.setColorAt(0.75, QColor(186, 230, 253, sheen_alpha))
        top_rim.setColorAt(1.0, QColor(255, 255, 255, 8))
        painter.setPen(QPen(top_rim, 1.0))
        painter.drawLine(
            QPointF(rect.left() + self.radius, rect.top() + 0.6),
            QPointF(rect.right() - self.radius, rect.top() + 0.6),
        )
        painter.restore()

        # Borda externa fina e discreta
        painter.setPen(QPen(border_color, 1.0))
        painter.drawPath(path)


class HeadingGauge(QWidget):
    """Bússola vetorial minimalista para exibir a orientação (yaw) do robô."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._yaw_deg = None
        self.setFixedSize(72, 72)

    def set_yaw_degrees(self, yaw_deg):
        if self._yaw_deg == yaw_deg:
            return
        self._yaw_deg = yaw_deg
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        cx = self.width() / 2.0
        cy = self.height() / 2.0
        radius = min(cx, cy) - 5.0

        # Anel de fundo
        painter.setPen(QPen(QColor(148, 163, 184, 42), 1.5))
        painter.setBrush(QColor(8, 13, 23, 180))
        painter.drawEllipse(QPointF(cx, cy), radius, radius)

        # Marcações cardeais
        for angle in range(0, 360, 45):
            rad = math.radians(angle)
            inner = radius - (5.0 if angle % 90 == 0 else 3.0)
            color = QColor(148, 163, 184, 130 if angle % 90 == 0 else 60)
            painter.setPen(QPen(color, 1.2 if angle % 90 == 0 else 1.0))
            painter.drawLine(
                QPointF(cx + math.cos(rad) * inner, cy + math.sin(rad) * inner),
                QPointF(cx + math.cos(rad) * (radius - 1.0), cy + math.sin(rad) * (radius - 1.0)),
            )

        if self._yaw_deg is None:
            painter.setPen(Qt.NoPen)
            painter.setBrush(QColor(100, 116, 139, 130))
            painter.drawEllipse(QPointF(cx, cy), 3.0, 3.0)
            return

        # Ponteiro rotacionado para o yaw real
        painter.save()
        painter.translate(cx, cy)
        painter.rotate(-self._yaw_deg)

        # Seta principal em ciano frio
        painter.setPen(QPen(QColor('#7DD3FC'), 1.2))
        painter.setBrush(QColor('#38BDF8'))
        arrow = QPainterPath()
        arrow.moveTo(radius - 6.0, 0.0)
        arrow.lineTo(-6.0, -5.0)
        arrow.lineTo(-2.5, 0.0)
        arrow.lineTo(-6.0, 5.0)
        arrow.closeSubpath()
        painter.drawPath(arrow)

        # Centro
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor('#F8FAFC'))
        painter.drawEllipse(QPointF(0.0, 0.0), 2.5, 2.5)
        painter.restore()
