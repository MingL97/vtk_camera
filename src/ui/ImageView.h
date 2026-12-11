#pragma once
// 2D 图像视图：自绘等比缩放。
// 教训（2026-12-11）：QLabel::setPixmap 会让 minimumSizeHint 长成图片原始尺寸
// （640x480），并排多栏时把 QMainWindow 自动撑宽且关栏后不回缩。
// 解法 = 自己存 QImage，paintEvent 内按当前控件尺寸缩放绘制，hint 与内容解耦。
#include <QImage>
#include <QLabel>
#include <QPainter>
#include <QPixmap>

namespace rgbd {

class ImageView : public QLabel {
 public:
  explicit ImageView(QWidget* parent = nullptr) : QLabel(parent) {
    setAlignment(Qt::AlignCenter);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setMinimumSize(80, 60);
  }
  void setImage(const QImage& img) {
    src_ = img;
    if (!img.isNull()) {
      const QSignalBlocker b(this);  // 清文字态但不触发额外重绘风暴
      setText(QString());
    }
    update();
  }
  void showText(const QString& t) {
    src_ = QImage();
    setText(t);
    update();
  }

 protected:
  QSize minimumSizeHint() const override { return QSize(80, 60); }
  QSize sizeHint() const override { return QSize(240, 180); }

  void paintEvent(QPaintEvent* e) override {
    if (src_.isNull()) { QLabel::paintEvent(e); return; }  // 文字态走默认
    QPainter p(this);
    const QPixmap pm = QPixmap::fromImage(src_).scaled(
        size(), Qt::KeepAspectRatio, Qt::SmoothTransformation);
    p.drawPixmap((width() - pm.width()) / 2, (height() - pm.height()) / 2, pm);
  }

 private:
  QImage src_;
};

}  // namespace rgbd
