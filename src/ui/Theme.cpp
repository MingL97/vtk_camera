#include "ui/Theme.h"

#include <QApplication>
#include <QDir>
#include <QFile>
#include <QPainter>
#include <QPen>
#include <QPixmap>
#include <QPolygonF>
#include <QPalette>
#include <QSettings>
#include <QString>

namespace rgbd {

bool systemPrefersDark() {
  QSettings reg("HKEY_CURRENT_USER\\Software\\Microsoft\\Windows\\CurrentVersion\\Themes\\Personalize",
                QSettings::NativeFormat);
  return reg.value("AppsUseLightTheme", 1).toInt() == 0;
}

namespace {
// 用 QPainter 现画一个对号图标存到临时目录供 QSS 引用——
// 保留原生"✓"勾选观感（用户反馈 2026-12-11：不要纯色块选中态），同时解决框线不清晰
QString ensureCheckIcon(bool dark) {
  // v2：对号改中性色（用户反馈 2026-12-11：不要蓝色，黑色即可）
  const QString path = QDir::tempPath() +
                       (dark ? "/rgbd_check_dark_v2.png" : "/rgbd_check_light_v2.png");
  if (QFile::exists(path)) return path;
  QPixmap pm(16, 16);
  pm.fill(Qt::transparent);
  QPainter p(&pm);
  p.setRenderHint(QPainter::Antialiasing);
  QPen pen(dark ? QColor(0xF2, 0xF2, 0xF7) : QColor(0x1C, 0x1C, 0x1E), 2.2);
  pen.setCapStyle(Qt::RoundCap);
  pen.setJoinStyle(Qt::RoundJoin);
  p.setPen(pen);
  p.drawPolyline(QPolygonF() << QPointF(3.2, 8.4) << QPointF(6.4, 11.6) << QPointF(12.8, 4.4));
  p.end();
  pm.save(path, "PNG");
  return path;
}

QString qssFor(bool dark) {
  QString q = R"QSS(
/* ---- 基座 ---- */
QWidget { font-family: "PingFang SC","Microsoft YaHei UI","Segoe UI",sans-serif;
          font-size: 13px; color: @TEXT@; }
QMainWindow, QDialog, QMenu, QToolTip { background: @BG@; }

/* ---- 菜单栏：卡片层，蓝色选中 ---- */
QMenuBar { background: @CARD@; border-bottom: 1px solid @LINE@; padding: 2px 6px; }
QMenuBar::item { padding: 4px 10px; border-radius: 6px; background: transparent; }
QMenuBar::item:selected { background: @SEL@; color: #0A84FF; }
QMenu { border: 1px solid @LINE@; border-radius: 10px; padding: 6px; }
QMenu::item { padding: 6px 26px 6px 14px; border-radius: 8px; }
QMenu::item:selected { background: #007AFF; color: white; }
QMenu::separator { height: 1px; background: @LINE@; margin: 6px 10px; }

/* ---- 工具栏（卡片 + 分组分隔条） ---- */
QToolBar { background: @CARD@; border: none; border-bottom: 1px solid @LINE@;
           padding: 8px 12px; spacing: 10px; }
QToolBar::separator { width: 1px; background: @LINE@; margin: 4px 6px; }
QToolBar QLabel { color: @SUB@; background: @CHIP@; border-radius: 8px;
                  padding: 3px 8px; }

/* ---- 胶囊按钮（默认=次级） ---- */
QToolButton, QPushButton { background: @FIELD@; color: @TEXT@;
              border: 1px solid @LINE2@; border-radius: 12px; padding: 6px 16px; }
QToolButton:hover, QPushButton:hover { background: @HOVER@; }
QToolButton:pressed, QPushButton:pressed { background: @PRESS@; }
QToolButton:disabled, QPushButton:disabled { background: @CHIP@; color: @FAINT@;
              border-color: @LINE@; }
QToolButton:checked { background: #007AFF; color: #FFFFFF; border-color: #007AFF; }
QToolButton::menu-indicator { image: none; }
QPushButton:default { background: #007AFF; color: #FFFFFF; border-color: #007AFF; }
/* 捕获主按钮：开始=绿 / 停止=红 */
QToolButton#capture { background: #34C759; color: #FFFFFF; border: none; }
QToolButton#capture:hover { background: #30D158; }
QToolButton#capture:checked { background: #FF3B30; }
QToolButton#capture:disabled { background: @CHIP@; color: @FAINT@; }
/* 录制选中=红，冻结选中=橙 */
QToolButton#rec:checked { background: #FF3B30; color: #FFFFFF; border-color: #FF3B30; }
QToolButton#freeze:checked { background: #FF9500; color: #FFFFFF; border-color: #FF9500; }

/* ---- 下拉框：保留原生箭头 ---- */
QComboBox, QSpinBox, QDoubleSpinBox {
  background: @FIELD@; border: 1px solid @LINE2@; border-radius: 10px;
  padding: 4px 10px; min-height: 20px; color: #0A84FF; }
QComboBox QAbstractItemView { background: @FIELD@; border: 1px solid @LINE2@;
  border-radius: 10px; selection-background-color: #007AFF;
  selection-color: #FFFFFF; outline: none; }

/* ---- 滑块 ---- */
QSlider::groove:horizontal { height: 4px; background: @LINE@; border-radius: 2px; }
QSlider::handle:horizontal { width: 18px; height: 18px; margin: -7px 0;
  border-radius: 9px; background: @FIELD@; border: 1px solid @LINE2@; }
QSlider::sub-page:horizontal { background: #007AFF; border-radius: 2px; }

/* ---- Dock ---- */
QDockWidget { color: @SUB@; font-weight: 600; }
QDockWidget::title { background: @CARD@; padding: 8px 12px;
                     border-bottom: 1px solid @LINE@; }

/* ---- 分段控件式标签页 ---- */
QTabWidget::pane { border: none; background: transparent; }
QTabBar { background: @CHIP@; border-radius: 9px; qproperty-drawBase: 0; }
QTabBar::tab { background: transparent; color: @SUB@; padding: 6px 18px;
               margin: 2px; border-radius: 7px; }
QTabBar::tab:selected { background: @FIELD@; color: @TEXT@;
                        border: 1px solid @LINE2@; }
QTabWidget#paramTabs QTabBar::tab { padding: 4px 12px; margin: 1px; }
QTabWidget#paramTabs::pane { border: 1px solid @LINE@; border-radius: 10px;
                             background: @FIELD@; top: -1px; }
QGroupBox { border: 1px solid @LINE@; border-radius: 10px; margin-top: 14px;
            background: transparent; font-weight: 600; }
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px;
                   color: @SUB@; }

/* ---- 状态栏（遥测条） ---- */
QStatusBar { background: @CARD@; color: @SUB@; border-top: 1px solid @LINE@; }
QStatusBar::item { border: none; }
QStatusBar QLabel { color: @SUB@; background: transparent; padding: 0 6px; }
QLabel#telemetryChip { background: @CHIP@; border-radius: 8px; padding: 2px 10px;
                       color: @SUB@; }

/* ---- 内容 ---- */
QTextEdit, QPlainTextEdit { background: @FIELD@; border: 1px solid @LINE@;
                            border-radius: 10px; padding: 6px; }
QTableView { background: @FIELD@; border: 1px solid @LINE@; border-radius: 10px;
             gridline-color: @CHIP@; selection-background-color: @SEL@;
             selection-color: @TEXT@; }
HeaderView::section { background: @CARD@; border: none;
                      border-bottom: 1px solid @LINE@; padding: 6px; }
QCheckBox { color: @TEXT@; background: transparent; spacing: 8px; }
QCheckBox::indicator { width: 16px; height: 16px; border-radius: 5px;
                       border: 1.5px solid @LINE2@; background: @FIELD@; }
QCheckBox::indicator:hover { border-color: @SUB@; }
QCheckBox::indicator:checked { border-color: @SUB@; image: url(@CHK@); }
QCheckBox::indicator:disabled { background: @CHIP@; border-color: @LINE@; }
QRadioButton { color: @TEXT@; }
QRadioButton::indicator { width: 16px; height: 16px; border-radius: 8px;
                          border: 1.5px solid @LINE2@; background: @FIELD@; }
QRadioButton::indicator:checked { border-color: @SUB@; image: url(@CHK@); }

/* ---- 细滚动条 ---- */
QScrollBar:vertical { background: transparent; width: 8px; margin: 2px; }
QScrollBar::handle:vertical { background: @LINE2@; border-radius: 3px; min-height: 30px; }
QScrollBar:horizontal { background: transparent; height: 8px; margin: 2px; }
QScrollBar::handle:horizontal { background: @LINE2@; border-radius: 3px; min-width: 30px; }
QScrollBar::add-line, QScrollBar::sub-line { height: 0; width: 0; }
)QSS";
  struct { const char* k; const char* d; const char* l; } tok[] = {
    {"@BG@",    "#1C1C1E", "#F2F2F7"},
    {"@CARD@",  "#2C2C2E", "#FFFFFF"},
    {"@FIELD@", "#3A3A3C", "#FFFFFF"},
    {"@CHIP@",  "#3A3A3C", "#F2F2F7"},
    {"@TEXT@",  "#F2F2F7", "#1C1C1E"},
    {"@SUB@",   "#98989F", "#6C6C70"},
    {"@FAINT@", "#5A5A5F", "#C7C7CC"},
    {"@LINE@",  "#3A3A3C", "#E5E5EA"},
    {"@LINE2@", "#48484A", "#D1D1D6"},
    {"@HOVER@", "#48484A", "#F2F2F7"},
    {"@PRESS@", "#5A5A5E", "#E5E5EA"},
    {"@SEL@",   "#3A3A4E", "#EBF2FF"},
  };
  for (auto& t : tok) q.replace(t.k, dark ? t.d : t.l);
  q.replace("@CHK@", QString(ensureCheckIcon(dark)).replace('\\', '/'));
  return q;
}
}  // namespace

void applyIosTheme(bool dark) {
  QApplication::setStyle("Fusion");
  QPalette pal;
  const QColor bg(dark ? 0x1C : 0xF2, dark ? 0x1C : 0xF2, dark ? 0x1E : 0xF7);
  const QColor card(dark ? 0x2C : 0xFF, dark ? 0x2C : 0xFF, dark ? 0x2E : 0xFF);
  const QColor text(dark ? 0xF2 : 0x1C, dark ? 0xF2 : 0x1C, dark ? 0xF7 : 0x1E);
  const QColor sub(dark ? 0x98 : 0x6C, dark ? 0x98 : 0x6C, dark ? 0x9F : 0x70);
  pal.setColor(QPalette::Window, bg);
  pal.setColor(QPalette::Base, card);
  pal.setColor(QPalette::Text, text);
  pal.setColor(QPalette::WindowText, text);
  pal.setColor(QPalette::Button, card);
  pal.setColor(QPalette::ButtonText, text);
  pal.setColor(QPalette::Highlight, QColor(0, 122, 255));
  pal.setColor(QPalette::HighlightedText, Qt::white);
  pal.setColor(QPalette::ToolTipBase, card);
  pal.setColor(QPalette::ToolTipText, text);
  pal.setColor(QPalette::PlaceholderText, sub);
  pal.setColor(QPalette::Disabled, QPalette::Text, sub);
  pal.setColor(QPalette::Disabled, QPalette::ButtonText, sub);
  QApplication::setPalette(pal);
  qApp->setStyleSheet(qssFor(dark));
}

}  // namespace rgbd
