// RGBD Lab 主窗口：组装根（源/管线/视图）+ iOS 风格操作闭环。
// 闭环原则：一切可关之物必可从菜单恢复；布局跨会话持久化。
#include <QAction>
#include <QActionGroup>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDateTime>
#include <QDir>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QScrollArea>
#include <QImage>
#include <QKeyEvent>
#include <QLabel>
#include <QMainWindow>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QPushButton>
#include <QScreen>
#include <QSettings>
#include <QSlider>
#include <QStatusBar>
#include <QSurfaceFormat>
#include <QTabWidget>
#include <QTextEdit>
#include <QTimer>
#include <QToolBar>
#include <QVBoxLayout>

#include <pcl/io/ply_io.h>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "ai/Segmenter.h"
#include "camera/Discover.h"
#include "camera/FakeSource.h"
#include "camera/ICameraSource.h"
#include "core/Log.h"
#include "camera/OpenNI2Source.h"
#include "camera/Recorder.h"
#include "camera/UvcCameraSource.h"
#include "proc/DepthViz.h"
#include "proc/MeshBuilder.h"
#include "proc/PointCloudBuilder.h"
#include "ui/ImageView.h"
#include "ui/Theme.h"
#include "ui/ViewerWidget.h"

using namespace rgbd;

class MainWindow : public QMainWindow {
 public:
  MainWindow() {
    setObjectName("MainWindow");
    viewer_ = new ViewerWidget(this);
    setCentralWidget(viewer_);

    buildActions();
    buildDocks();
    buildMenus();
    refreshSourceList();

    // 轮询定时器（上一版重写时丢失，start() 空指针崩溃的根因）
    timer_ = new QTimer(this);
    timer_->setInterval(33);
    connect(timer_, &QTimer::timeout, this, &MainWindow::tick);
    cleanClock_.start();
    loadUiState();
    loadCalib();
    buildTelemetry();
    {
      QSettings s("rgbd-lab", "RGBD Lab");
      themeMode_ = s.value("ui/theme", 0).toInt();
    }
    applyTheme();

    // 上次布局恢复（首次运行用默认）
    QSettings s("rgbd-lab", "RGBD Lab");
    restoreGeometry(s.value("geometry").toByteArray());
    restoreState(s.value("windowState").toByteArray());
    if (!isVisible()) resize(1280, 820);
    updateStatusHint();
  }

  ~MainWindow() override { stop(); }

  bool smokeOpenni(int ms) { return smoke("o:", ms, "openni"); }
  bool smokeUvc(int ms) { return smoke("u:", ms, "uvc"); }
  bool smokeFake(int ms) { return smoke("fake", ms, "fake"); }

  bool smoke(const QString& sel, int ms, const char* tag) {
    show();
    int k = sourceBox_->findData(sel);
    if (k < 0)
      for (int i = 0; i < sourceBox_->count(); ++i)
        if (sourceBox_->itemData(i).toString().startsWith(sel)) { k = i; break; }
    if (k < 0) { logf("SMOKE[%s] no matching source (%s)", tag, sel.toUtf8().constData()); return false; }
    sourceBox_->setCurrentIndex(k);
    framesSeen_ = 0;
    start();
    if (!source_) { printf("SMOKE: source open failed\n"); return false; }
    QElapsedTimer t;
    t.start();
    // 模拟用户动作：1/3 时把 2D 面板拖出浮动，2/3 时贴回（曾触发渲染重入 AV）
    bool floated = false, reflowed = false;
    while (static_cast<int>(t.elapsed()) < ms) {
      if (!floated && t.elapsed() > ms / 3) {
        logf("SMOKE action: dock -> floating");
        dock2d_->setFloating(true);
        floated = true;
      } else if (floated && !reflowed && t.elapsed() > ms * 2 / 3) {
        logf("SMOKE action: dock -> docked");
        dock2d_->setFloating(false);
        reflowed = true;
      }
      QCoreApplication::processEvents(QEventLoop::AllEvents, 10);
    }
    const int n = framesSeen_;
    stop();
    logf("SMOKE[%s] frames=%d", tag, n);
    return n > 0;
  }

 protected:
  void closeEvent(QCloseEvent* e) override {
    QSettings s("rgbd-lab", "RGBD Lab");
    s.setValue("geometry", saveGeometry());
    s.setValue("windowState", saveState());
    saveUiState();
    saveCalib();
    QMainWindow::closeEvent(e);
  }

  void keyPressEvent(QKeyEvent* e) override {
    if (e->key() == Qt::Key_F11) { toggleCentralFullscreen(); return; }
    if (e->key() == Qt::Key_Escape && fullscreen_) { toggleCentralFullscreen(); return; }
    if (e->key() == Qt::Key_F && !e->modifiers()) { viewer_->resetView(); return; }
    if (e->key() == Qt::Key_F12) { takeScreenshot(); return; }
    QMainWindow::keyPressEvent(e);
  }

  // ---------- B. 常驻遥测状态条 ----------
  void buildTelemetry() {
    auto chip = [this](const QString& t) {
      auto* l = new QLabel(t, this);
      l->setObjectName("telemetryChip");
      return l;
    };
    devDot_ = chip("● 待命");
    fpsLbl_ = chip("FPS —");
    geomLbl_ = chip("点 — / 面 —");
    calibLbl_ = chip("标定 —");
    aiLbl_ = chip("AI 关");
    recLbl_ = chip("⏺ 00:00");
    recLbl_->hide();
    statusBar()->addPermanentWidget(devDot_);
    statusBar()->addPermanentWidget(fpsLbl_);
    statusBar()->addPermanentWidget(geomLbl_);
    statusBar()->addPermanentWidget(calibLbl_);
    statusBar()->addPermanentWidget(aiLbl_);
    statusBar()->addPermanentWidget(recLbl_);
  }

  void setDot(const QString& color, const QString& text) {
    if (!devDot_) return;
    devDot_->setText(text);
    devDot_->setStyleSheet("color:" + color + ";");
  }

  void updateCalibBadge() {
    if (!calibLbl_) return;
    if (source_ && source_->name().find("OpenNI2") == std::string::npos)
      calibLbl_->setText("标定 —");
    else
      calibLbl_->setText(calibOn_ ? "标定 手动" : "标定 自动FOV");
  }

  // ---------- F. 主题（跟随系统/浅色/深色） ----------
  void applyTheme() {
    const bool dark = themeMode_ == 2 || (themeMode_ == 0 && rgbd::systemPrefersDark());
    rgbd::applyIosTheme(dark);
    if (viewer_) viewer_->setDark(dark);
    if (themeFollowAct_) themeFollowAct_->setChecked(themeMode_ == 0);
    if (themeLightAct_) themeLightAct_->setChecked(themeMode_ == 1);
    if (themeDarkAct_) themeDarkAct_->setChecked(themeMode_ == 2);
    QSettings s("rgbd-lab", "RGBD Lab");
    s.setValue("ui/theme", themeMode_);
    logf("THEME mode=%d dark=%d", themeMode_, (int)dark);
  }

  void takeScreenshot() {
    QScreen* scr = screen();
    if (!scr) return;
    QPixmap pm = scr->grabWindow(winId());
    QDir().mkpath("screenshots");
    const QString name = QString("screenshots/shot_%1.png")
                             .arg(QDateTime::currentDateTime().toString("yyMMdd_hhmmss"));
    if (pm.save(name)) {
      logf("SCREENSHOT %s", name.toStdString().c_str());
      statusBar()->showMessage("截图已保存: " + name, 4000);
    }
  }

 private slots:
  void start() {
    stop();
    const QString sel = sourceBox_->currentData().toString();
    QString replayPath;
    if (sel == "replay") {
      replayPath = pendingReplay_.isEmpty() ? pickReplayFile() : pendingReplay_;
      if (replayPath.isEmpty()) return;
    } else if (!sel.startsWith("o:") && !sel.startsWith("u:") && sel != "fake") {
      QMessageBox::information(this, "开始", "请先选择一台设备，或点「设备检测」刷新列表。");
      return;
    }
    // 工厂：初次创建与断流重连共用（重连必须用全新实例，复用死设备 close 会挂）
    const QString selC = sel;
    const QString rp = replayPath;
    sourceFactory_ = [selC, rp]() -> std::shared_ptr<ICameraSource> {
      if (selC.startsWith("o:")) {
        auto s = std::make_shared<OpenNI2Source>();
        s->setDeviceUri(selC.mid(2).toStdString());
        return s;
      }
      if (selC.startsWith("u:")) {
        auto s = std::make_shared<UvcCameraSource>();
        s->setDeviceIndex(selC.mid(2).toInt());
        return s;
      }
      if (selC == "fake") return std::make_shared<FakeSource>();
      if (selC == "replay") {
        auto r = std::make_shared<ReplaySource>();
        r->setPath(rp.toStdString());
        r->setLoop(true);
        return r;
      }
      return nullptr;
    };
    source_ = sourceFactory_();
    wdEnabled_ = sel.startsWith("o:") || sel.startsWith("u:");
    wdState_ = 0;
    // ★ open 挪出 UI 线程：个别设备（IR 模组等）的 MF 激活调用可阻塞数秒~假死，
    //   同步 open 曾直接冻结整个窗口（2026-12-10 实测）
    openState_ = 0;
    btnGuard_ = true;
    captureAct_->setChecked(false);
    captureAct_->setText("… 打开中");
    captureAct_->setEnabled(false);
    btnGuard_ = false;
    statusBar()->showMessage(
        QString("正在打开 %1 ...").arg(QString::fromStdString(source_->name())));
    std::shared_ptr<ICameraSource> holder = source_;
    auto* state = &openState_;
    std::thread([holder, state]() mutable {
      std::string err;
      const bool ok = holder->open(&err);
      if (!ok) logf("OPEN THREAD FAIL %s", err.c_str());
      state->store(ok ? 1 : 2);
    }).detach();
    if (!openPoll_) {
      openPoll_ = new QTimer(this);
      openPoll_->setInterval(150);
      connect(openPoll_, &QTimer::timeout, this, [this] { pollOpen(); });
    }
    openWaitTicks_ = 0;
    openWarned_ = false;
    openPoll_->start();
  }

  void pollOpen() {
    const int s = openState_.load();
    if (s == 0) {
      ++openWaitTicks_;
      if (openWaitTicks_ == 40 && !openWarned_) {  // 6s
        openWarned_ = true;
        logf("OPEN still pending after 6s");
        statusBar()->showMessage("打开较慢（设备无响应/带宽不足）；界面可用，稍后自动完成或失败");
      }
      return;  // 继续等
    }
    openPoll_->stop();
    if (!source_) return;  // 等待期间被 stop 清掉
    if (s == 2) {
      logf("START FAIL src=%s", source_->name().c_str());
      QMessageBox::warning(this, "打开失败",
                           QString::fromStdString(source_->name()) +
                           "\n\n打开失败（详见日志）。\n提示：可「设备检测」排查，或试其他设备。");
      source_.reset();
      btnGuard_ = true;
      captureAct_->setEnabled(true);
      captureAct_->setChecked(false);
      captureAct_->setText("▶ 开始");
      btnGuard_ = false;
      updateStatusHint();
      return;
    }
    logf("START OK src=%s", source_->name().c_str());
    frozen_ = false;
    if (actFreeze_) actFreeze_->setChecked(false);
    frames_ = 0;
    lastMesh_ = MeshData{};
    emaD_.clear();
    emaN_.clear();
    meshClock_.invalidate();
    lastFrameAt_.restart();
    clock_.start();
    btnGuard_ = true;
    captureAct_->setEnabled(true);
    captureAct_->setChecked(true);
    captureAct_->setText("■ 停止");
    btnGuard_ = false;
    recAct_->setEnabled(true);
    saveAct_->setEnabled(true);
    setDot("#34C759", "● 运行");
    updateCalibBadge();
    timer_->start();
    updateStatusHint();
  }

  void stop() {
    if (openPoll_ && openPoll_->isActive()) {
      // 打开流程还在后台线程：对象由线程的 shared_ptr 续命，这里不重复 close
      openPoll_->stop();
      logf("STOP while open pending");
      source_.reset();
      if (captureAct_) {
        btnGuard_ = true;
        captureAct_->setEnabled(true);
        captureAct_->setChecked(false);
        captureAct_->setText("▶ 开始");
        btnGuard_ = false;
      }
      return;
    }
    if (source_) logf("STOP src=%s frames=%d", source_->name().c_str(), framesSeen_);
    if (timer_) timer_->stop();
    {  // 清掉 AI 发布，避免旧类图染色新源
      std::lock_guard<std::mutex> lk(aiMtx_);
      labelPub_.reset();
      overlayPub_.reset();
      lastInst_.clear();
    }
    if (recorder_) { recorder_->close(); if (recAct_) recAct_->setChecked(false); }
    if (source_ && wdState_ == 0) source_->close();  // 死设备不同步 close（会挂），交给后台/析构
    source_.reset();
    wdState_ = 0;
    wdFailStreak_ = 0;
    wdEnabled_ = false;
    abandonedSources_.clear();
    sourceFactory_ = nullptr;
    if (captureAct_) {
      btnGuard_ = true;
      captureAct_->setEnabled(true);
      captureAct_->setChecked(false);
      captureAct_->setText("▶ 开始");
      btnGuard_ = false;
      recAct_->setEnabled(false);
      saveAct_->setEnabled(false);
    }
    if (recLbl_) recLbl_->hide();
    if (devDot_) setDot("#8E8E93", "● 停止");
    if (recorder_) recorder_.reset();
    updateStatusHint();
  }

  void openReplay() {
    QString path = pickReplayFile();
    if (path.isEmpty()) return;
    sourceBox_->setCurrentIndex(sourceBox_->findData("replay"));
    pendingReplay_ = path;
    start();
    pendingReplay_.clear();
  }

  void toggleRecord(bool on) {
    if (on) {
      QString path = QFileDialog::getSaveFileName(this, "录制到文件",
                                                  "capture.rgbd", "RGBD 录制 (*.rgbd)");
      if (path.isEmpty()) { recAct_->setChecked(false); return; }
      recorder_.reset(new Recorder);
      if (!recorder_->open(path.toStdString())) {
        QMessageBox::warning(this, "录制", "无法创建文件: " + path);
        recorder_.reset();
        recAct_->setChecked(false);
        return;
      }
      recAct_->setText("⏹ 停止");
      recStart_.restart();
      if (recLbl_) recLbl_->show();
    } else {
      if (recorder_) recorder_->close();
      recorder_.reset();
      recAct_->setText("⏺ 录制");
      if (recLbl_) recLbl_->hide();
    }
  }

  // 统一导出入口：一个按钮，格式在保存对话框里选（PLY 点云 / OBJ 网格）
  void exportModel() {
    QString path = QFileDialog::getSaveFileName(this, "导出模型", "model.ply",
                                                "PLY 点云 (*.ply);;OBJ 网格 (*.obj)");
    if (path.isEmpty()) return;
    if (!path.contains('.')) path += ".ply";
    if (path.endsWith(".obj", Qt::CaseInsensitive)) doSaveObj(path);
    else doSavePly(path);
  }

  void ensureCloud() {  // 网格模式下点云可能未构建：从最近帧现场重建
    if (lastCloud_ && !lastCloud_->empty()) return;
    if (!lastFrame_ || lastFrame_->depth_mm.empty()) return;
    BuildOptions o;
    o.voxel = voxelBox_->value();
    o.median3 = medianBox_->isChecked();
    o.holeFill = holeBox_->isChecked();
    o.edgeSkipMm = edgeSlider_->value();
    o.maxZ = maxZBox_->value();
    o.colorByHeight = lastFrame_->rgb.empty();
    lastCloud_ = buildCloud(*lastFrame_, o);
  }

  void doSavePly(const QString& path) {
    ensureCloud();
    if (!lastCloud_ || lastCloud_->empty()) {
      QMessageBox::information(this, "导出", "没有可保存的点云（确认正在采集且源含深度）。");
      return;
    }
    int rc = pcl::io::savePLYFileBinary(path.toStdString(), *lastCloud_);
    statusBar()->showMessage(rc == 0 ? "已保存 " + path : "保存失败", 5000);
  }

  // ---------- AI（F-11/F-12）：加载/推理全在后台线程，UI 零阻塞 ----------
  QString resolveModel() {
    const QStringList cands = {modelPath_, "../../" + modelPath_,
                               QDir::currentPath() + "/" + modelPath_};
    for (const QString& c : cands)
      if (QFile::exists(c)) return c;
    return modelPath_;
  }

  void startAiLoad() {
    if (aiBusyLoad_) return;
    aiBusyLoad_ = true;
    if (!seg_) seg_ = std::make_unique<Segmenter>();
    Segmenter* s = seg_.get();
    const std::string p = resolveModel().toStdString();
    aiStatus_->setText("模型加载中…");
    logf("AI load begin %s", p.c_str());
    std::thread([this, s, p]() {
      std::string err;
      const bool ok = s->load(p, &err);
      segReady_ = ok;
      aiBusyLoad_ = false;
      logf("AI load %s %s", ok ? "OK" : "FAIL", err.c_str());
      QMetaObject::invokeMethod(this, [this, ok, err] {
        aiStatus_->setText(ok ? QString("模型已加载，等待首帧…")
                              : QString("加载失败: %1").arg(QString::fromStdString(err)));
      }, Qt::QueuedConnection);
    }).detach();
  }

  void aiPump(const std::vector<uint8_t>& rgbBuf, int rw, int rh) {
    if (!aiBox_->isChecked()) return;
    if (!segReady_) { startAiLoad(); return; }
    if (aiBusy_) return;
    const int hz = aiHzSlider_ ? aiHzSlider_->value() : 8;
    const int minInterval = 1000 / hz;
    if (aiClock_.isValid() && aiClock_.elapsed() < minInterval) return;
    aiBusy_ = true;
    aiClock_.restart();
    cv::Mat src(rh, rw, CV_8UC3, const_cast<uint8_t*>(rgbBuf.data()));
    cv::Mat input = src.clone();
    const float conf = confSlider_->value() / 100.f;
    Segmenter* s = seg_.get();
    std::thread([this, s, input, conf]() {
      std::vector<SegInstance> inst;
      std::string err;
      if (s->run(input, &inst, &err, conf)) publishAi(input, inst);
      else logf("AI run FAIL %s", err.c_str());
      aiBusy_ = false;
    }).detach();
  }

  void publishAi(const cv::Mat& rgb, const std::vector<SegInstance>& inst) {
    auto lbl = std::make_shared<cv::Mat>(rgb.rows, rgb.cols, CV_16SC1, cv::Scalar(-1));
    cv::Mat ov = rgb.clone();
    for (const SegInstance& si : inst) {
      if (si.mask.empty() || si.mask.rows != rgb.rows || si.mask.cols != rgb.cols) continue;
      unsigned char pc[3];
      classPalette(si.cls, pc);
      for (int y = 0; y < rgb.rows; ++y) {
        const uchar* mp = si.mask.ptr<uchar>(y);
        int16_t* lp = lbl->ptr<int16_t>(y);
        cv::Vec3b* op = ov.ptr<cv::Vec3b>(y);
        for (int x = 0; x < rgb.cols; ++x) {
          if (!mp[x] || lp[x] >= 0) continue;
          lp[x] = static_cast<int16_t>(si.cls);
          op[x][0] = static_cast<uchar>(op[x][0] * 0.55 + pc[0] * 0.45);
          op[x][1] = static_cast<uchar>(op[x][1] * 0.55 + pc[1] * 0.45);
          op[x][2] = static_cast<uchar>(op[x][2] * 0.55 + pc[2] * 0.45);
        }
      }
    }
    for (const SegInstance& si : inst) {
      unsigned char pc[3];
      classPalette(si.cls, pc);
      const cv::Scalar col(pc[0], pc[1], pc[2]);
      cv::rectangle(ov, si.box & cv::Rect(0, 0, ov.cols, ov.rows), col, 2);
      char txt[96];
      snprintf(txt, sizeof txt, "%s %.0f%%", si.className.c_str(), si.score * 100.0);
      cv::putText(ov, txt, cv::Point(si.box.x, std::max(12, si.box.y - 5)),
                  cv::FONT_HERSHEY_SIMPLEX, 0.5, col, 1);
    }
    {
      std::lock_guard<std::mutex> lk(aiMtx_);
      labelPub_ = lbl;
      overlayPub_ = std::make_shared<const cv::Mat>(std::move(ov));
      lastInst_ = inst;
    }
    const size_t n = inst.size();
    QMetaObject::invokeMethod(this, [this, n] {
      aiStatus_->setText(QString("上次结果: %1 实例 @ %2")
                             .arg(n)
                             .arg(QDateTime::currentDateTime().toString("HH:mm:ss")));
      if (aiLbl_ && aiBox_->isChecked())
        aiLbl_->setText(QString("AI %1Hz·%2物").arg(aiHzSlider_->value()).arg(n));
    }, Qt::QueuedConnection);
  }

  void exportCsv() {
    std::vector<SegInstance> snap;
    { std::lock_guard<std::mutex> lk(aiMtx_); snap = lastInst_; }
    if (snap.empty()) {
      QMessageBox::information(this, "统计CSV", "暂无 AI 结果（勾选启用并等一次推理完成）。");
      return;
    }
    QString path = QFileDialog::getSaveFileName(this, "导出统计", "segments.csv", "CSV (*.csv)");
    if (path.isEmpty()) return;
    FILE* fp = fopen(path.toStdString().c_str(), "w");
    if (!fp) { QMessageBox::warning(this, "统计CSV", "无法写入"); return; }
    fprintf(fp, "index,class,score,x,y,w,h,area_px\n");
    for (size_t i = 0; i < snap.size(); ++i) {
      const int area = snap[i].mask.empty() ? 0 : cv::countNonZero(snap[i].mask);
      fprintf(fp, "%zu,%s,%.3f,%d,%d,%d,%d,%d\n", i, snap[i].className.c_str(), snap[i].score,
              snap[i].box.x, snap[i].box.y, snap[i].box.width, snap[i].box.height, area);
    }
    fclose(fp);
    logf("CSV saved %s rows=%zu", path.toStdString().c_str(), snap.size());
    statusBar()->showMessage("已导出 " + path, 4000);
  }

  void showDepth(ImageView* view, const std::vector<uint16_t>& d, int w, int h) {
    static std::vector<uint8_t> rgb;
    colorizeDepth(d.data(), w, h, colBox_->currentIndex(), &rgb);
    QImage img(rgb.data(), w, h, w * 3, QImage::Format_RGB888);
    view->setImage(img.copy());
  }

  void applyEma(Frame* f) {
    const size_t sz = f->depth_mm.size();
    if (!sz) return;
    if (emaD_.size() != sz) { emaD_.assign(sz, 0.f); emaN_.assign(sz, 0); }
    for (size_t i = 0; i < sz; ++i) {
      const uint16_t d = f->depth_mm[i];
      if (!d) continue;
      if (emaN_[i] == 0) {
        emaD_[i] = static_cast<float>(d);
        emaN_[i] = 1;
      } else {
        emaD_[i] = emaD_[i] * 0.82f + d * 0.18f;  // α=0.18：压结构光高频噪声
        if (emaN_[i] < 250) ++emaN_[i];
        f->depth_mm[i] = static_cast<uint16_t>(emaD_[i] + 0.5f);
      }
    }
  }

  void doSaveObj(const QString& path) {
    if (lastMesh_.tris.empty() && lastFrame_ && !lastFrame_->depth_mm.empty()) {
      MeshOptions mo;
      mo.stride = strideBox_->currentIndex() + 1;
      mo.jumpMm = jumpSlider_->value();
      mo.maxZ = maxZBox_->value();
      {
        std::lock_guard<std::mutex> lk(aiMtx_);
        if (aiBox_->isChecked() && labelPub_ && labelPub_->rows == lastFrame_->height &&
            labelPub_->cols == lastFrame_->width)
          mo.classMap = static_cast<const int16_t*>(
              static_cast<const void*>(labelPub_->data));
      }
      lastMesh_ = buildMesh(*lastFrame_, mo);
    }
    if (lastMesh_.tris.empty()) {
      QMessageBox::information(this, "导出", "没有可保存的网格（确认正在采集且源含深度）。");
      return;
    }
    FILE* fp = fopen(path.toStdString().c_str(), "w");
    if (!fp) { QMessageBox::warning(this, "导出", "无法写入文件"); return; }
    fprintf(fp, "# RGBD Lab mesh  verts=%zu tris=%zu\n",
            lastMesh_.xyz.size() / 3, lastMesh_.tris.size() / 3);
    for (size_t i = 0; i + 2 < lastMesh_.xyz.size(); i += 3)
      fprintf(fp, "v %g %g %g\n", lastMesh_.xyz[i], lastMesh_.xyz[i + 1], lastMesh_.xyz[i + 2]);
    for (size_t t = 0; t + 2 < lastMesh_.tris.size(); t += 3)
      fprintf(fp, "f %d %d %d\n", lastMesh_.tris[t] + 1, lastMesh_.tris[t + 1] + 1,
              lastMesh_.tris[t + 2] + 1);
    fclose(fp);
    logf("SAVE OBJ %s", path.toStdString().c_str());
    statusBar()->showMessage("已保存 " + path, 5000);
  }

  void freeze(bool on) {
    frozen_ = on;
    if (on) statusBar()->showMessage("已冻结：画面保持当前帧", 0);
    else updateStatusHint();
  }

  // 源下拉=设备清单：o:uri / u:index / replay / fake（检测后每台设备直接可选）
  void refreshSourceList(bool reenumerate = true) {
    const QString keep = sourceBox_->currentData().toString();
    if (reenumerate) lastDevices_ = discoverDevices();
    sourceBox_->blockSignals(true);
    sourceBox_->clear();
    int nR = 0, nU = 0;
    for (const DeviceEntry& d : lastDevices_) {
      if (d.backend == "OpenNI2") {
        sourceBox_->addItem(QString("RGBD: %1").arg(d.name), "o:" + d.id);
        ++nR;
      } else if (d.backend == "UVC") {
        sourceBox_->addItem(QString("摄像头: %1").arg(d.name),
                            QString("u:%1").arg(d.nativeIndex));
        ++nU;
      }
    }
    if (nR == 0 && nU == 0)
      sourceBox_->addItem(lastDevices_.isEmpty() ? "(点「设备检测」枚举设备)"
                                                 : "(未发现 RGBD/UVC 设备)",
                          QString());
    sourceBox_->insertSeparator(sourceBox_->count());
    sourceBox_->addItem("回放录制文件...", "replay");
    sourceBox_->addItem("模拟数据 (自测)", "fake");
    const int k = sourceBox_->findData(keep);
    if (k >= 0) sourceBox_->setCurrentIndex(k);
    sourceBox_->blockSignals(false);
    if (reenumerate) logf("DEVICES rgbd=%d uvc=%d", nR, nU);
  }

  void discoverDevicesDlg() {
    lastDevices_ = discoverDevices();
    refreshSourceList(false);
    const auto& devs = lastDevices_;
    QDialog dlg(this);
    dlg.setWindowTitle("设备检测结果");
    dlg.resize(620, 460);
    auto* lay = new QVBoxLayout(&dlg);
    auto* view = new QTextEdit(&dlg);
    view->setReadOnly(true);
    QString txt;
    if (devs.isEmpty()) {
      txt = "未检测到任何设备。\n\n排查清单：\n"
            "1) Astra 驱动：运行 PCL 3rdParty/OpenNI2/OpenNI-Windows-x64-2.2.msi\n"
            "2) USB 是否插好供电是否充足（RGBD 建议接主机后置口）\n"
            "3) UVC 不可见：设置 → 隐私 → 相机，允许桌面应用访问";
    } else {
      for (const auto& d : devs) {
        txt += QString("【%1】%2\n    ID: %3\n").arg(d.backend, d.name, d.id);
        for (const auto& c : d.caps) txt += "    - " + c + "\n";
        txt += "\n";
      }
      txt += "说明：FOV 行给出近似内参（R-1 兜底）；「硬件注册」支持则彩色对位无需手填外参。";
    }
    view->setText(txt);
    lay->addWidget(view);
    auto* box = new QDialogButtonBox(QDialogButtonBox::Close, &dlg);
    QObject::connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    QObject::connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    lay->addWidget(box);
    dlg.exec();
  }

  void about() {
    QMessageBox::about(this, "关于 RGBD Lab",
                       "<b>RGBD Lab</b> — Astra/深度相机 RGB-D 工作台（阶段1）<br>"
                       "Qt5 + OpenNI2 + Media Foundation + PCL + VTK9<br>"
                       "路线：采集可视化 → 重建 → AI 语义（见 docs/）");
  }

  void tick() {
    if (!source_ || frozen_) return;
    Frame f;
    if (!source_->next(&f, 0)) return;

    // 二分调试开关（临时）：DBG_SKIP2D / DBG_SKIPRENDER
    static const bool dbgSkip2D = !qEnvironmentVariable("DBG_SKIP2D").isEmpty();
    static const bool dbgSkipRender = !qEnvironmentVariable("DBG_SKIPRENDER").isEmpty();
    if (!dbgSkip2D && !f.rgb.empty()) {
      const int rw = f.rgbWidth > 0 ? f.rgbWidth : f.width;
      const int rh = f.rgbHeight > 0 ? f.rgbHeight : f.height;
      aiPump(f.rgb, rw, rh);
      std::shared_ptr<const cv::Mat> ov;
      { std::lock_guard<std::mutex> lk(aiMtx_); ov = overlayPub_; }
      if (aiBox_->isChecked() && ov && ov->cols == rw && ov->rows == rh) {
        QImage img(ov->data, ov->cols, ov->rows, static_cast<int>(ov->step),
                   QImage::Format_RGB888);
        rgbView_->setImage(img.copy());
      } else {
        QImage img(f.rgb.data(), rw, rh, rw * 3, QImage::Format_RGB888);
        rgbView_->setImage(img.copy());
      }
    } else {
      rgbView_->showText("无彩色画面");
    }
    if (!dbgSkip2D && !f.depth_mm.empty()) {
      showDepth(depthView_, f.depth_mm, f.width, f.height);
    } else {
      depthView_->showText("无深度数据（UVC 仅可见光）");
    }

    lastFrameAt_.restart();
    if (recorder_) recorder_->write(f);   // 录原始数据；融合/网格是下游可复现处理
    lastFrame_ = std::make_shared<Frame>(f);  // 供另一模式下的 PLY/OBJ 现场重建
    if (emaBox_->isChecked()) applyEma(&f);
    if (calibOn_) applyCalib(&f);         // F-03 手动标定覆盖（录制里保留的是自动标定）
    const int surf = surfBox_->currentIndex();  // 0点云 1网格 2两者
    BuildOptions opt;
    opt.voxel = voxelBox_->value();
    opt.median3 = medianBox_->isChecked();
    opt.holeFill = holeBox_->isChecked();
    opt.edgeSkipMm = edgeSlider_->value();
    opt.maxZ = maxZBox_->value();
    opt.colorByHeight = f.rgb.empty();
    {  // F-12：AI 类图可用则 3D 按类上色（与深度尺寸一致才生效）
      std::lock_guard<std::mutex> lk(aiMtx_);
      if (aiBox_->isChecked() && labelPub_ &&
          labelPub_->rows == f.height && labelPub_->cols == f.width)
        opt.classMap = static_cast<const int16_t*>(static_cast<const void*>(labelPub_->data));
    }
    // F-07 A/B：清洗视图独立于显示模式（网格模式也要有），4Hz 节流
    if (!dbgSkip2D && !f.depth_mm.empty() &&
        (!cleanClock_.isValid() || cleanClock_.elapsed() >= 250)) {
      static std::vector<uint16_t> clean;
      cleanDepthOnly(f, opt, &clean);
      showDepth(cleanView_, clean, f.width, f.height);
      cleanClock_.restart();
    }
    if (surf != 1) {
      lastCloud_ = buildCloud(f, opt);
      if (!dbgSkipRender) viewer_->setCloud(lastCloud_);
    }
    if (surf != 0 && !dbgSkipRender && meshClock_.elapsed() >= 250) {
      // 网格重建实测 ~190ms/帧 → 4Hz 节流重建，中间帧只旋转视角
      MeshOptions mo;
      mo.stride = strideBox_->currentIndex() + 1;
      mo.jumpMm = jumpSlider_->value();
      mo.maxZ = opt.maxZ;
      mo.useRgb = true;
      mo.classMap = opt.classMap;
      lastMesh_ = buildMesh(f, mo);
      viewer_->setMesh(lastMesh_);
      meshClock_.restart();
    }

    ++frames_;
    ++framesSeen_;
    if (clock_.elapsed() > 500) {
      double fps = frames_ * 1000.0 / clock_.elapsed();
      frames_ = 0;
      clock_.restart();
      logf("RUN fps=%.1f pts=%zu tris=%zu src=%s", fps,
           lastCloud_ ? lastCloud_->size() : 0, lastMesh_.tris.size() / 3,
           source_->name().c_str());
      if (fpsLbl_) fpsLbl_->setText(QString("FPS %1").arg(fps, 0, 'f', 1));
      if (geomLbl_)
        geomLbl_->setText(QString("%1k 点 / %2k 面")
                              .arg((lastCloud_ ? (double)lastCloud_->size() : 0.0) / 1000, 0, 'f', 1)
                              .arg(lastMesh_.tris.size() / 3000.0, 0, 'f', 1));
      if (recorder_ && recLbl_) {
        const int sec = static_cast<int>(recStart_.elapsed() / 1000);
        recLbl_->setText(QString("⏺ %1:%2").arg(sec / 60, 2, 10, QChar('0'))
                                                .arg(sec % 60, 2, 10, QChar('0')));
      }
    }
  }

 private:
  QString pickReplayFile() {
    return QFileDialog::getOpenFileName(this, "选择录制文件", QString(),
                                        "RGBD 录制 (*.rgbd);;所有文件 (*)");
  }

  void buildActions() {
    toolbar_ = addToolBar("控制");
    toolbar_->setObjectName("mainToolbar");
    toolbar_->setMovable(false);

    sourceBox_ = new QComboBox(this);
    sourceBox_->setMinimumWidth(190);
    refreshSourceList(false);

    toolbar_->addWidget(new QLabel("🎥 源/设备"));
    toolbar_->addWidget(sourceBox_);
    auto* findAct = new QAction("设备检测", this);
    findAct->setText("🔍 设备检测");
    connect(findAct, &QAction::triggered, this, &MainWindow::discoverDevicesDlg);
    toolbar_->addAction(findAct);

    // 开始/停止合并为单个状态主按钮（绿↔红，iOS 语义）
    captureAct_ = new QAction("▶ 开始", this);
    captureAct_->setCheckable(true);
    connect(captureAct_, &QAction::toggled, this, [this](bool on) {
      if (btnGuard_) return;
      if (on) start();
      else stop();
    });
    actFreeze_ = new QAction("❄ 冻结", this);
    actFreeze_->setCheckable(true);
    actFreeze_->setShortcut(QKeySequence(Qt::Key_Space));
    connect(actFreeze_, &QAction::toggled, this, &MainWindow::freeze);
    recAct_ = new QAction("⏺ 录制", this);
    recAct_->setCheckable(true);
    recAct_->setEnabled(false);
    recAct_->setShortcut(QKeySequence("R"));
    connect(recAct_, &QAction::toggled, this, &MainWindow::toggleRecord);
    saveAct_ = new QAction("⤓ 导出", this);
    saveAct_->setEnabled(false);
    saveAct_->setShortcut(QKeySequence("S"));
    saveAct_->setToolTip("导出点云 PLY 或网格 OBJ（S），弹窗中选格式");
    connect(saveAct_, &QAction::triggered, this, &MainWindow::exportModel);
    toolbar_->addAction(captureAct_);
    toolbar_->addAction(actFreeze_);
    toolbar_->addAction(recAct_);
    toolbar_->addSeparator();
    toolbar_->addAction(saveAct_);

    // 表面模式（体素/EMA 等参数已迁到右侧参数面板）
    toolbar_->addSeparator();
    toolbar_->addWidget(new QLabel("🧊 表面"));
    surfBox_ = new QComboBox(this);
    surfBox_->addItems({"点云", "网格", "两者"});
    surfBox_->setCurrentIndex(1);  // 默认网格
    toolbar_->addWidget(surfBox_);
    toolbar_->addSeparator();
    auto* fitAct = new QAction("🎯 取景", this);
    fitAct->setToolTip("把视角重新框到当前场景（快捷键 F）");
    connect(fitAct, &QAction::triggered, this, [this] {
      viewer_->resetView();
      statusBar()->showMessage("已取景到当前场景", 2000);
    });
    toolbar_->addAction(fitAct);
    connect(surfBox_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            [this](int i) { viewer_->setSurfaceMode(i); });
    connect(emaBox_, &QCheckBox::toggled, this,
            [this](bool) { emaD_.clear(); emaN_.clear(); });

    // 语义色（QToolButton objectName → Theme QSS）
    if (auto* w = toolbar_->widgetForAction(captureAct_)) w->setObjectName("capture");
    if (auto* w = toolbar_->widgetForAction(recAct_)) w->setObjectName("rec");
    if (auto* w = toolbar_->widgetForAction(actFreeze_)) w->setObjectName("freeze");
  }

  void buildDocks() {
    // ---- 2D 视图：并排多栏，勾选决定同时显示几路（替代原标签页单选）----
    dock2d_ = new QDockWidget("2D 视图", this);
    dock2d_->setObjectName("dock2d");
    dock2d_->setAllowedAreas(Qt::AllDockWidgetAreas);
    auto* d2 = new QWidget(dock2d_);
    auto* dv = new QVBoxLayout(d2);
    dv->setContentsMargins(6, 4, 6, 6);
    dv->setSpacing(4);
    auto* sel = new QHBoxLayout();
    sel->addWidget(new QLabel("同时显示:", d2));
    showRgb_ = new QCheckBox("可见光", d2);
    showRgb_->setChecked(true);
    showDepth_ = new QCheckBox("深度(原始)", d2);
    showDepth_->setChecked(true);
    showClean_ = new QCheckBox("深度(已清洗)", d2);
    sel->addWidget(showRgb_);
    sel->addWidget(showDepth_);
    sel->addWidget(showClean_);
    sel->addStretch();
    dv->addLayout(sel);
    auto* cols = new QHBoxLayout();
    cols->setSpacing(6);
    auto mkCol = [&](const QString& title, ImageView*& view, QCheckBox* chk) -> QWidget* {
      auto* box = new QWidget(d2);
      auto* bv = new QVBoxLayout(box);
      bv->setContentsMargins(0, 0, 0, 0);
      bv->setSpacing(2);
      auto* t = new QLabel(title, box);
      t->setStyleSheet("color:#6C6C70;font-weight:600;padding:1px 4px;");
      bv->addWidget(t);
      view = new ImageView(box);
      view->showText("等待数据…");
      bv->addWidget(view, 1);
      cols->addWidget(box, 1);
      connect(chk, &QCheckBox::toggled, box, &QWidget::setVisible);
      box->setVisible(chk->isChecked());
      return box;
    };
    colRgb_ = mkCol("可见光", rgbView_, showRgb_);
    colDepth_ = mkCol("深度(原始)", depthView_, showDepth_);
    colClean_ = mkCol("深度(已清洗)", cleanView_, showClean_);
    dv->addLayout(cols, 1);
    dock2d_->setWidget(d2);
    addDockWidget(Qt::BottomDockWidgetArea, dock2d_);
    resizeDocks({dock2d_}, {300}, Qt::Vertical);

    // ---- 右侧参数面板（F-02/F-07/F-03 验收载体）----
    paramDock_ = new QDockWidget("参数", this);
    paramDock_->setObjectName("paramDock");
    auto* pw = new QWidget(paramDock_);
    auto* pv = new QVBoxLayout(pw);

    // ---- 参数页按目标画面分组（用户反馈 2026-12-11：看不出参数管哪个画面）----
    auto* tabsP = new QTabWidget(pw);
    tabsP->setObjectName("paramTabs");
    tabsP->setDocumentMode(true);
    // 关闭滚动箭头 → QTabBar 在宽度不足时自动折行，5 个标签全部可见（修 2026-12-11
    // 用户反馈"只看到前三栏、没有箭头提示还能往后翻"）
    tabsP->tabBar()->setUsesScrollButtons(false);
    tabsP->tabBar()->setExpanding(false);

    auto* pageRgb = new QWidget;
    auto* frgb = new QFormLayout(pageRgb);
    auto* noteRgb = new QLabel(
        "本画面显示相机原始彩色图，无独立参数。\n"
        "勾选 AI 后自动在本画面叠加：类别色块 + 检测框 + 标签。", pageRgb);
    noteRgb->setWordWrap(true);
    frgb->addRow(noteRgb);

    auto* pageD = new QWidget;
    auto* fD = new QFormLayout(pageD);
    colBox_ = new QComboBox(pageD);
    colBox_->addItems({"灰度", "距离伪彩(经典)", "分物体着色"});
    colBox_->setCurrentIndex(1);
    fD->addRow("深度着色", colBox_);
    connect(colBox_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            [this](int) { cleanClock_.invalidate(); });
    medianBox_ = new QCheckBox("3×3 中值滤波", pageD);
    medianBox_->setChecked(true);
    holeBox_ = new QCheckBox("小洞填补", pageD);
    holeBox_->setChecked(true);
    fD->addRow(medianBox_);
    fD->addRow(holeBox_);
    emaBox_ = new QCheckBox("时域融合(静架)", pageD);
    connect(emaBox_, &QCheckBox::toggled, this,
            [this](bool) { emaD_.clear(); emaN_.clear(); });
    fD->addRow(emaBox_);
    auto* noteD = new QLabel(
        "提示：中值/补洞/融合同时决定「深度(已清洗)」页内容与 3D 反投影质量（对照前两页即 A/B）。", pageD);
    noteD->setWordWrap(true);
    fD->addRow(noteD);

    auto* page3 = new QWidget;
    auto* f3d = new QFormLayout(page3);
    voxelBox_ = new QDoubleSpinBox(page3);
    voxelBox_->setRange(0.0, 0.1);
    voxelBox_->setSingleStep(0.005);
    voxelBox_->setValue(0.01);
    voxelBox_->setSuffix(" m");
    f3d->addRow("体素降采样", voxelBox_);
    strideBox_ = new QComboBox(page3);
    strideBox_->addItems({"1 (密)", "2 (默认)", "3 (疏)"});
    strideBox_->setCurrentIndex(1);
    f3d->addRow("网格步长", strideBox_);
    auto* edgeRow = new QHBoxLayout();
    edgeSlider_ = new QSlider(Qt::Horizontal, page3);
    edgeSlider_->setRange(0, 200);
    edgeSlider_->setValue(60);
    edgeVal_ = new QLabel("60mm", page3);
    edgeRow->addWidget(edgeSlider_);
    edgeRow->addWidget(edgeVal_);
    f3d->addRow("边缘剔除", edgeRow);
    connect(edgeSlider_, &QSlider::valueChanged, this,
            [this](int v) { edgeVal_->setText(QString("%1mm%2").arg(v).arg(v ? "" : "(关)")); });
    auto* jumpRow = new QHBoxLayout();
    jumpSlider_ = new QSlider(Qt::Horizontal, page3);
    jumpSlider_->setRange(30, 200);
    jumpSlider_->setValue(90);
    jumpVal_ = new QLabel("90mm", page3);
    jumpRow->addWidget(jumpSlider_);
    jumpRow->addWidget(jumpVal_);
    f3d->addRow("成面跳变", jumpRow);
    connect(jumpSlider_, &QSlider::valueChanged, this,
            [this](int v) { jumpVal_->setText(QString("%1mm").arg(v)); });
    maxZBox_ = new QDoubleSpinBox(page3);
    maxZBox_->setRange(0.8, 6.0);
    maxZBox_->setSingleStep(0.5);
    maxZBox_->setValue(4.0);
    maxZBox_->setSuffix(" m");
    f3d->addRow("量程上限", maxZBox_);
    axesBox_ = new QCheckBox("显示坐标轴罗盘", page3);
    axesBox_->setChecked(true);
    connect(axesBox_, &QCheckBox::toggled, this,
            [this](bool on) { viewer_->setAxesVisible(on); });
    f3d->addRow(axesBox_);
    auto* note3 = new QLabel("以上仅影响中央 3D 视图（点云/网格/AI 类色），不改深度图本身。", page3);
    note3->setWordWrap(true);
    f3d->addRow(note3);

    auto* pageA = new QWidget;
    auto* fA = new QFormLayout(pageA);
    aiBox_ = new QCheckBox("启用异步推理", pageA);
    fA->addRow(aiBox_);
    connect(aiBox_, &QCheckBox::toggled, this, [this](bool on) {
      if (aiLbl_) aiLbl_->setText(on ? QString("AI %1Hz").arg(aiHzSlider_->value())
                                     : QString("AI 关"));
    });
    auto* hzRow = new QHBoxLayout();
    aiHzSlider_ = new QSlider(Qt::Horizontal, pageA);
    aiHzSlider_->setRange(1, 15);
    aiHzSlider_->setValue(8);
    aiHzVal_ = new QLabel("8 Hz", pageA);
    hzRow->addWidget(new QLabel("频率", pageA));
    hzRow->addWidget(aiHzSlider_);
    hzRow->addWidget(aiHzVal_);
    fA->addRow(hzRow);
    connect(aiHzSlider_, &QSlider::valueChanged, this, [this](int v) {
      aiHzVal_->setText(QString("%1 Hz").arg(v));
      if (aiLbl_ && aiBox_->isChecked()) aiLbl_->setText(QString("AI %1Hz").arg(v));
    });
    auto* crow = new QHBoxLayout();
    confSlider_ = new QSlider(Qt::Horizontal, pageA);
    confSlider_->setRange(10, 90);
    confSlider_->setValue(35);
    confVal_ = new QLabel("0.35", pageA);
    crow->addWidget(new QLabel("置信度", pageA));
    crow->addWidget(confSlider_);
    crow->addWidget(confVal_);
    fA->addRow(crow);
    connect(confSlider_, &QSlider::valueChanged, this,
            [this](int v) { confVal_->setText(QString::number(v / 100.0, 'f', 2)); });
    aiStatus_ = new QLabel("模型：未加载", pageA);
    aiStatus_->setWordWrap(true);
    fA->addRow(aiStatus_);
    auto* mbtn = new QPushButton("选择模型…", pageA);
    connect(mbtn, &QPushButton::clicked, this, [this] {
      QString p = QFileDialog::getOpenFileName(this, "选择 ONNX",
                                               QDir::currentPath(), "ONNX (*.onnx)");
      if (p.isEmpty()) return;
      modelPath_ = p;
      segReady_ = false;
      seg_.reset();
      std::lock_guard<std::mutex> lk(aiMtx_);
      labelPub_.reset();
      overlayPub_.reset();
      lastInst_.clear();
    });
    fA->addRow(mbtn);
    auto* csvBtn = new QPushButton("导出统计 CSV", pageA);
    connect(csvBtn, &QPushButton::clicked, this, &MainWindow::exportCsv);
    fA->addRow(csvBtn);
    auto* noteA = new QLabel(
        "结果作用于：可见光页（叠加框）与 3D（按类上色）。频率上限受 CPU 制约：实测单次 ~105ms，>9Hz 自动降频。", pageA);
    noteA->setWordWrap(true);
    fA->addRow(noteA);

    auto* pageC = new QWidget;
    auto* fC = new QVBoxLayout(pageC);
    calibLabel_ = new QLabel("当前：自动(FOV近似)", pageC);
    calibLabel_->setWordWrap(true);
    fC->addWidget(calibLabel_);
    auto* calBtn = new QPushButton("手动标定…", pageC);
    connect(calBtn, &QPushButton::clicked, this, &MainWindow::openCalibDialog);
    auto* calClr = new QPushButton("恢复自动", pageC);
    connect(calClr, &QPushButton::clicked, this, [this] {
      calibOn_ = false;
      calibLabel_->setText("当前：自动(FOV近似)");
      saveCalib();
      updateCalibBadge();
    });
    auto* calRow = new QHBoxLayout();
    calRow->addWidget(calBtn);
    calRow->addWidget(calClr);
    fC->addLayout(calRow);
    auto* noteC = new QLabel(
        "标定覆盖采集帧的内参/外参（影响 2D↔3D 对位与彩色点云精度），对全部画面生效。", pageC);
    noteC->setWordWrap(true);
    fC->addWidget(noteC);
    fC->addStretch();

    tabsP->addTab(pageRgb, "可见光");
    tabsP->addTab(pageD, "深度");
    tabsP->addTab(page3, "3D");
    tabsP->addTab(pageA, "AI");
    tabsP->addTab(pageC, "标定");
    pv->addWidget(tabsP);
    pv->addStretch();
    paramDock_->setWidget(pw);
    addDockWidget(Qt::RightDockWidgetArea, paramDock_);
    resizeDocks({paramDock_}, {300}, Qt::Horizontal);

    // 断流看门狗（R-4）
    wdTimer_ = new QTimer(this);
    wdTimer_->setInterval(1000);
    connect(wdTimer_, &QTimer::timeout, this, [this] { watchdog(); });
    wdTimer_->start();
  }

  // 热插拔看门狗（修 2026-12-11 C1 点验失败）：
  // 旧版缺陷=只重试 3 次即终态，插回无人再试；且对死设备同步 close() 可能永久挂起。
  // 新版=断流后放弃旧对象（后台 fire-and-forget 关闭），新建源实例重开；
  //      失败进入"丢失监护"，每 4s 无限重试，插回即自动恢复。
  void watchdog() {
    if (wdState_ == 1) return;  // 重连尝试进行中
    if (wdState_ == 2) {        // 设备丢失：持续监护热插拔
      if (!sourceFactory_) return;
      if (wdRetryClock_.elapsed() > 4000) beginReconnect();
      return;
    }
    if (!wdEnabled_ || !source_ || !timer_->isActive() || frozen_) return;
    if (!lastFrameAt_.isValid()) lastFrameAt_.restart();
    if (lastFrameAt_.elapsed() > 3000) beginReconnect();
  }

  void beginReconnect() {
    wdState_ = 1;
    if (timer_) timer_->stop();
    logf("WD reconnect attempt (fresh instance)...");
    setDot("#FF9500", "● 重连中");
    statusBar()->showMessage("流中断，正在重连…（插入设备后会自动恢复）");
    // ★ 立即弃用旧实例并后台 close——不释放旧句柄的话 OpenNI2 拒绝二次打开
    //（2026-12-11 二验失败根因：失败路径从不 close，新 open 永远 "already open"）
    if (source_) {
      auto dead = source_;
      abandonedSources_.push_back(dead);
      source_.reset();
      std::thread([dead]() {
        dead->close();
        logf("WD old instance close returned");
      }).detach();
    }
    auto factory = sourceFactory_;
    const bool escalate = wdFailStreak_ >= 1;  // 第二次起升级：重置驱动设备表
    std::thread([this, factory, escalate]() {
      std::shared_ptr<ICameraSource> ns;
      for (int i = 0; i < 2 && !ns; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(700));
        if (escalate && i == 1) {
          logf("WD escalate: OpenNI driver reset");
          rgbd::OpenNI2Source::resetDriver();
          std::this_thread::sleep_for(std::chrono::milliseconds(400));
        }
        try {
          auto cand = factory ? factory() : nullptr;
          std::string err;
          if (cand && cand->open(&err)) ns = cand;
          else logf("WD open fail: %s", err.c_str());
        } catch (...) { logf("WD open threw exception"); }
      }
      QMetaObject::invokeMethod(
          this, [this, ns]() { onReconnected(ns); }, Qt::QueuedConnection);
    }).detach();
  }

  void onReconnected(const std::shared_ptr<ICameraSource>& ns) {
    if (wdState_ != 1) return;  // 期间被 stop() 接管
    if (ns) {
      source_ = ns;
      wdState_ = 0;
      wdFailStreak_ = 0;
      abandonedSources_.clear();
      setDot("#34C759", "● 运行");
      lastFrameAt_.restart();
      updateCalibBadge();
      timer_->start();
      logf("WD reconnected OK with fresh instance");
      statusBar()->showMessage("设备已自动恢复", 3000);
    } else {
      wdState_ = 2;
      ++wdFailStreak_;
      wdRetryClock_.restart();
      setDot("#FF3B30", "● 设备丢失(插回自动重连)");
      logf("WD attempt failed (streak=%d), watching hot-plug every 4s", wdFailStreak_);
    }
  }

  void applyCalib(Frame* f) {
    f->depthK = {cDk_[0], cDk_[1], cDk_[2], cDk_[3]};
    f->colorK = {cCk_[0], cCk_[1], cCk_[2], cCk_[3]};
    // 欧拉角(ZYX,度) → R
    const double cz = std::cos(cEuler_[2] * 0.0174533), sz = std::sin(cEuler_[2] * 0.0174533);
    const double cy = std::cos(cEuler_[1] * 0.0174533), sy = std::sin(cEuler_[1] * 0.0174533);
    const double cx = std::cos(cEuler_[0] * 0.0174533), sx = std::sin(cEuler_[0] * 0.0174533);
    f->depthToColor.R = {
        cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx,
        sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx,
        -sy, cy * sx, cy * cx};
    f->depthToColor.t = {cT_[0], cT_[1], cT_[2]};
  }

  void openCalibDialog() {
    // 重构 2026-12-11：原 13 行长表单超屏截断 → 分组卡片 + 滚动 + 宽输入
    QDialog dlg(this);
    dlg.setWindowTitle("手动标定 (F-03)");
    dlg.resize(620, 540);
    auto* outer = new QVBoxLayout(&dlg);

    auto* hint = new QLabel(
        "当前自动标定：FOV 近似（fx=fy≈570.3，cx/cy=图像中心）。\n"
        "填入实测/自标定值并勾选启用后，将覆盖采集帧的内参与外参（对全部画面生效，录制文件仍保留原始自动值）。",
        &dlg);
    hint->setWordWrap(true);
    hint->setStyleSheet("color:#8E8E93;");
    outer->addWidget(hint);

    auto spin = [](double v, double lo, double hi, double step, int dec, const QString& suf) {
      auto* s = new QDoubleSpinBox;
      s->setRange(lo, hi);
      s->setDecimals(dec);
      s->setSingleStep(step);
      s->setValue(v);
      s->setSuffix(suf);
      s->setButtonSymbols(QAbstractSpinBox::NoButtons);  // 去小箭头，纯净数字框
      s->setMinimumWidth(120);
      s->setAlignment(Qt::AlignRight);
      return s;
    };
    QDoubleSpinBox* dk[4]; QDoubleSpinBox* ck[4]; QDoubleSpinBox* tt[3]; QDoubleSpinBox* eu[3];
    static const char* kNames[4] = {"fx", "fy", "cx", "cy"};
    static const char* tNames[3] = {"tx", "ty", "tz"};
    static const char* eNames[3] = {"rx", "ry", "rz"};
    for (int i = 0; i < 4; ++i) {
      dk[i] = spin(calibOn_ ? cDk_[i] : 570.3, 1, 9999, 1, 1, " px");
      ck[i] = spin(calibOn_ ? cCk_[i] : 570.3, 1, 9999, 1, 1, " px");
    }
    for (int i = 0; i < 3; ++i) {
      tt[i] = spin(calibOn_ ? cT_[i] : 0.0, -5, 5, 0.001, 3, " m");
      eu[i] = spin(calibOn_ ? cEuler_[i] : 0.0, -180, 180, 0.5, 2, " °");
    }
    auto* page = new QWidget(&dlg);
    auto* col = new QVBoxLayout(page);
    col->setSpacing(10);
    auto addGroup = [&](const QString& title, const char** names, QDoubleSpinBox** sps,
                        int n, int cols) {
      auto* box = new QGroupBox(title, page);
      auto* g = new QGridLayout(box);
      g->setHorizontalSpacing(14);
      for (int i = 0; i < n; ++i) {
        const int r = i / cols, c = i % cols;
        g->addWidget(new QLabel(names[i], box), r, c * 2);
        g->addWidget(sps[i], r, c * 2 + 1);
      }
      col->addWidget(box);
    };
    addGroup("深度内参", kNames, dk, 4, 2);
    addGroup("彩色内参", kNames, ck, 4, 2);
    addGroup("平移 t（depth→color）", tNames, tt, 3, 3);
    addGroup("旋转（欧拉 ZYX）", eNames, eu, 3, 3);
    col->addStretch();
    auto* scroll = new QScrollArea(&dlg);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setWidget(page);
    outer->addWidget(scroll, 1);

    auto* foot = new QHBoxLayout();
    auto* enable = new QCheckBox("启用手动标定（覆盖自动）", &dlg);
    enable->setChecked(calibOn_);
    auto* resetBtn = new QPushButton("填充当前自动值", &dlg);
    connect(resetBtn, &QPushButton::clicked, &dlg, [&] {
      dk[0]->setValue(570.3); dk[1]->setValue(570.3);
      dk[2]->setValue(320.0); dk[3]->setValue(240.0);
      for (int i = 0; i < 4; ++i) ck[i]->setValue(dk[i]->value());
      for (int i = 0; i < 3; ++i) { tt[i]->setValue(0); eu[i]->setValue(0); }
    });
    auto* btns = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    btns->button(QDialogButtonBox::Ok)->setText("保存");
    btns->button(QDialogButtonBox::Cancel)->setText("取消");
    QObject::connect(btns, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(btns, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    foot->addWidget(enable);
    foot->addStretch();
    foot->addWidget(resetBtn);
    foot->addWidget(btns);
    outer->addLayout(foot);
    if (dlg.exec() != QDialog::Accepted) return;
    calibOn_ = enable->isChecked();
    if (calibOn_) {
      for (int i = 0; i < 4; ++i) { cDk_[i] = dk[i]->value(); cCk_[i] = ck[i]->value(); }
      for (int i = 0; i < 3; ++i) { cT_[i] = tt[i]->value(); cEuler_[i] = eu[i]->value(); }
      calibLabel_->setText(QString("当前：手动 fx=%1 t=(%2,%3,%4)m")
                               .arg(cDk_[0], 0, 'f', 1)
                               .arg(cT_[0], 0, 'f', 3).arg(cT_[1], 0, 'f', 3).arg(cT_[2], 0, 'f', 3));
    } else {
      calibLabel_->setText("当前：自动(FOV近似)");
    }
    saveCalib();
    updateCalibBadge();
  }

  void saveCalib() {
    QSettings s("rgbd-lab", "RGBD Lab");
    s.setValue("calib/on", calibOn_);
    for (int i = 0; i < 4; ++i) { s.setValue(QString("calib/dk%1").arg(i), cDk_[i]);
                                  s.setValue(QString("calib/ck%1").arg(i), cCk_[i]); }
    for (int i = 0; i < 3; ++i) { s.setValue(QString("calib/t%1").arg(i), cT_[i]);
                                  s.setValue(QString("calib/euler%1").arg(i), cEuler_[i]); }
  }

  void loadCalib() {
    QSettings s("rgbd-lab", "RGBD Lab");
    calibOn_ = s.value("calib/on", false).toBool();
    for (int i = 0; i < 4; ++i) {
      cDk_[i] = s.value(QString("calib/dk%1").arg(i), 570.0).toDouble();
      cCk_[i] = s.value(QString("calib/ck%1").arg(i), 570.0).toDouble();
    }
    for (int i = 0; i < 3; ++i) {
      cT_[i] = s.value(QString("calib/t%1").arg(i), 0.0).toDouble();
      cEuler_[i] = s.value(QString("calib/euler%1").arg(i), 0.0).toDouble();
    }
    if (calibOn_)
      calibLabel_->setText(QString("当前：手动 fx=%1 t=(%2,%3,%4)m")
                               .arg(cDk_[0], 0, 'f', 1)
                               .arg(cT_[0], 0, 'f', 3).arg(cT_[1], 0, 'f', 3).arg(cT_[2], 0, 'f', 3));
  }

  void saveUiState() {
    QSettings s("rgbd-lab", "RGBD Lab");
    s.setValue("ui/voxel", voxelBox_->value());
    s.setValue("ui/ema", emaBox_->isChecked());
    s.setValue("ui/stride", strideBox_->currentIndex());
    s.setValue("ui/colmap_v2", colBox_->currentIndex());
    s.setValue("ui/axes", axesBox_->isChecked());
    s.setValue("ui/show_rgb", showRgb_->isChecked());
    s.setValue("ui/show_depth", showDepth_->isChecked());
    s.setValue("ui/show_clean", showClean_->isChecked());
    s.setValue("ui/median", medianBox_->isChecked());
    s.setValue("ui/hole", holeBox_->isChecked());
    s.setValue("ui/edge", edgeSlider_->value());
    s.setValue("ui/jump", jumpSlider_->value());
    s.setValue("ui/maxz", maxZBox_->value());
  }

  void loadUiState() {
    QSettings s("rgbd-lab", "RGBD Lab");
    if (!s.contains("ui/voxel")) return;
    voxelBox_->setValue(s.value("ui/voxel").toDouble());
    emaBox_->setChecked(s.value("ui/ema").toBool());
    strideBox_->setCurrentIndex(s.value("ui/stride").toInt());
    colBox_->setCurrentIndex(s.value("ui/colmap_v2", 1).toInt());  // 换键名绕开旧默认(分物体)
    axesBox_->setChecked(s.value("ui/axes", true).toBool());
    showRgb_->setChecked(s.value("ui/show_rgb", true).toBool());
    showDepth_->setChecked(s.value("ui/show_depth", true).toBool());
    showClean_->setChecked(s.value("ui/show_clean", false).toBool());
    medianBox_->setChecked(s.value("ui/median", true).toBool());
    holeBox_->setChecked(s.value("ui/hole", true).toBool());
    edgeSlider_->setValue(s.value("ui/edge").toInt());
    jumpSlider_->setValue(s.value("ui/jump").toInt());
    maxZBox_->setValue(s.value("ui/maxz").toDouble());
  }

  void buildMenus() {
    auto* mb = menuBar();
    auto* file = mb->addMenu("文件(&F)");
    auto* openRep = new QAction("打开回放…", this);
    openRep->setShortcut(QKeySequence::Open);
    connect(openRep, &QAction::triggered, this, &MainWindow::openReplay);
    file->addAction(openRep);
    file->addAction(saveAct_);
    file->addSeparator();
    file->addAction("退出", this, &QWidget::close);

    auto* view = mb->addMenu("视图(&V)");
    // 闭环核心：任何可关面板都能从这里找回来
    view->addAction(dock2d_->toggleViewAction());
    view->addAction(paramDock_->toggleViewAction());
    view->addAction(toolbar_->toggleViewAction());
    view->addSeparator();
    auto* resetAct = new QAction("复位视角", this);
    resetAct->setShortcut(QKeySequence("F"));
    connect(resetAct, &QAction::triggered, this, [this] { viewer_->resetView(); });
    view->addAction(resetAct);
    auto* fullAct = new QAction("全屏中央视图", this);
    fullAct->setShortcut(QKeySequence(Qt::Key_F11));
    connect(fullAct, &QAction::triggered, this, &MainWindow::toggleCentralFullscreen);
    view->addAction(fullAct);

    auto* appear = view->addMenu("外观");
    auto* tgrp = new QActionGroup(this);
    themeFollowAct_ = new QAction("跟随系统", tgrp);
    themeLightAct_ = new QAction("浅色", tgrp);
    themeDarkAct_ = new QAction("深色", tgrp);
    for (auto* a : {themeFollowAct_, themeLightAct_, themeDarkAct_}) {
      a->setCheckable(true);
      appear->addAction(a);
    }
    connect(themeFollowAct_, &QAction::triggered, this, [this] { themeMode_ = 0; applyTheme(); });
    connect(themeLightAct_, &QAction::triggered, this, [this] { themeMode_ = 1; applyTheme(); });
    connect(themeDarkAct_, &QAction::triggered, this, [this] { themeMode_ = 2; applyTheme(); });

    auto* tools = mb->addMenu("工具(&T)");
    tools->addAction("设备检测", this, &MainWindow::discoverDevicesDlg);
    auto* shotAct = new QAction("截图", this);
    shotAct->setShortcut(QKeySequence(Qt::Key_F12));
    connect(shotAct, &QAction::triggered, this, &MainWindow::takeScreenshot);
    tools->addAction(shotAct);
    tools->addAction("手动标定…", this, &MainWindow::openCalibDialog);

    auto* help = mb->addMenu("帮助(&H)");
    help->addAction("关于", this, &MainWindow::about);
  }

  void toggleCentralFullscreen() {
    fullscreen_ = !fullscreen_;
    if (fullscreen_) {
      dock2dClosedBeforeFs_ = !dock2d_->isVisible();  // 先记录再隐藏，退出时还原
      dock2d_->setVisible(false);
      toolbar_->setVisible(false);
      menuBar()->setVisible(false);
      viewer_->setFocus();
    } else {
      toolbar_->setVisible(true);
      menuBar()->setVisible(true);
      dock2d_->setVisible(!dock2dClosedBeforeFs_);
    }
  }

  void updateStatusHint() {
    statusBar()->showMessage("就绪：选源后点「开始」；视图菜单可开关面板");
  }

  ViewerWidget* viewer_ = nullptr;
  ImageView* rgbView_ = nullptr;
  ImageView* depthView_ = nullptr;
  QDockWidget* dock2d_ = nullptr;
  QToolBar* toolbar_ = nullptr;
  QLabel* devDot_ = nullptr;
  QLabel* fpsLbl_ = nullptr;
  QLabel* geomLbl_ = nullptr;
  QLabel* calibLbl_ = nullptr;
  QLabel* aiLbl_ = nullptr;
  QLabel* recLbl_ = nullptr;
  QElapsedTimer recStart_;
  QAction* themeFollowAct_ = nullptr;
  QAction* themeLightAct_ = nullptr;
  QAction* themeDarkAct_ = nullptr;
  int themeMode_ = 0;
  QComboBox* sourceBox_ = nullptr;
  QComboBox* surfBox_ = nullptr;
  QVector<DeviceEntry> lastDevices_;
  QCheckBox* emaBox_ = nullptr;
  QDoubleSpinBox* voxelBox_ = nullptr;
  QElapsedTimer meshClock_;
  // 参数面板 / 标定 / 看门狗
  QDockWidget* paramDock_ = nullptr;
  ImageView* cleanView_ = nullptr;
  QComboBox* strideBox_ = nullptr;
  QComboBox* colBox_ = nullptr;
  QCheckBox* axesBox_ = nullptr;
  QCheckBox* showRgb_ = nullptr;
  QCheckBox* showDepth_ = nullptr;
  QCheckBox* showClean_ = nullptr;
  QWidget* colRgb_ = nullptr;
  QWidget* colDepth_ = nullptr;
  QWidget* colClean_ = nullptr;
  QCheckBox* medianBox_ = nullptr;
  QCheckBox* holeBox_ = nullptr;
  QSlider* edgeSlider_ = nullptr;
  QSlider* jumpSlider_ = nullptr;
  QLabel* edgeVal_ = nullptr;
  QLabel* jumpVal_ = nullptr;
  QLabel* calibLabel_ = nullptr;
  QDoubleSpinBox* maxZBox_ = nullptr;
  bool calibOn_ = false;
  double cDk_[4] = {570, 570, 320, 240};
  double cCk_[4] = {570, 570, 320, 240};
  double cT_[3] = {0, 0, 0};
  double cEuler_[3] = {0, 0, 0};
  QElapsedTimer lastFrameAt_;
  QElapsedTimer cleanClock_;
  QTimer* wdTimer_ = nullptr;
  int wdState_ = 0;  // 0 正常 / 1 重连尝试中 / 2 丢失监护(无限重试)
  int wdFailStreak_ = 0;
  bool wdEnabled_ = false;
  QElapsedTimer wdRetryClock_;
  std::vector<std::shared_ptr<ICameraSource>> abandonedSources_;
  std::function<std::shared_ptr<ICameraSource>()> sourceFactory_;
  // AI（F-11/F-12）
  std::unique_ptr<Segmenter> seg_;
  std::atomic<bool> segReady_{false}, aiBusy_{false}, aiBusyLoad_{false};
  QElapsedTimer aiClock_;
  std::mutex aiMtx_;
  std::shared_ptr<const cv::Mat> labelPub_;    // CV_16SC1 类图（rgb 尺寸）
  std::shared_ptr<const cv::Mat> overlayPub_;  // CV_8UC3 2D 叠加图
  std::vector<SegInstance> lastInst_;
  QCheckBox* aiBox_ = nullptr;
  QLabel* aiStatus_ = nullptr;
  QSlider* confSlider_ = nullptr;
  QLabel* confVal_ = nullptr;
  QSlider* aiHzSlider_ = nullptr;
  QLabel* aiHzVal_ = nullptr;
  QString modelPath_ = "models/yolov8n-seg.onnx";
  std::vector<float> emaD_;
  std::vector<uint8_t> emaN_;
  MeshData lastMesh_;
  std::shared_ptr<Frame> lastFrame_;  // 最近采集帧（跨模式导出兜底）
  QAction* captureAct_ = nullptr;
  bool btnGuard_ = false;  // 程序性 setChecked/setText 时防 toggled 回环
  QAction* recAct_ = nullptr;
  QAction* saveAct_ = nullptr;
  QAction* actFreeze_ = nullptr;
  QTimer* timer_ = nullptr;
  QElapsedTimer clock_;
  long frames_ = 0;
  int framesSeen_ = 0;
  bool frozen_ = false;
  bool fullscreen_ = false;
  bool dock2dClosedBeforeFs_ = false;
  QString pendingReplay_;

  std::shared_ptr<ICameraSource> source_;  // shared：后台 open 线程可安全续命
  std::atomic<int> openState_{0};  // 0 pending / 1 ok / 2 fail
  QTimer* openPoll_ = nullptr;
  int openWaitTicks_ = 0;
  bool openWarned_ = false;
  std::unique_ptr<Recorder> recorder_;
  pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr lastCloud_;
};

namespace rgbd { int runDump(const char* outDir, double seconds); }

// --test-lidar [COM] [baud] [秒]：RPLIDAR 官方 SDK 全序列自测（connect→reset→info→motor→scan→统计）
#ifdef RPLIDAR_SDK_ENABLED
#include <sl_lidar.h>
static int runLidarTest(int argc, char** argv, int argi) {
  setvbuf(stdout, nullptr, _IONBF, 0);
  using namespace sl;
  const std::string port = (argi < argc) ? argv[argi] : "COM24";
  const int baud = (argi + 1 < argc) ? std::atoi(argv[argi + 1]) : 115200;
  const double secs = (argi + 2 < argc) ? std::atof(argv[argi + 2]) : 5.0;

  auto drvRes = createLidarDriver();
  if (!drvRes) { printf("LIDAR createLidarDriver fail\n"); return 2; }
  ILidarDriver* drv = *drvRes;
  auto chRes = createSerialPortChannel(port, baud);
  if (!chRes) { printf("LIDAR channel create fail\n"); return 2; }
  IChannel* chn = *chRes;
  if (!SL_IS_OK(drv->connect(chn))) {
    printf("LIDAR connect fail（口被占？拔插一次雷达再试）\n");
    return 3;
  }
  // v2：不 reset（该模块复位后启动慢/行为未知），直接多次重试 getInfo
  sl_lidar_response_device_info_t info{};
  bool got = false;
  for (int i = 0; i < 3 && !got; ++i) {
    got = SL_IS_OK(drv->getDeviceInfo(info, 2500));
    if (!got) { printf("INFO 重试 %d...\n", i + 1); std::this_thread::sleep_for(std::chrono::milliseconds(1200)); }
  }
  if (got) {
    printf("INFO model=%d fw=0x%04x hw=%d\n", (int)info.model,
           (unsigned)info.firmware_version, (int)info.hardware_version);
  } else {
    printf("INFO 无应答：固件应答帧与官方 SDK 解析不匹配（定制版）。\n");
    printf("→ 转自制解析路线（裸串口 + 已捕获的帧格式）\n");
    drv->disconnect();
    return 6;
  }

  printf("setMotorSpeed(default) → 0x%x\n", (unsigned)drv->setMotorSpeed());
  std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  printf("startScan → 0x%x（注意雷达是否起转！）\n", (unsigned)drv->startScan(0, 1));

  std::vector<sl_lidar_response_measurement_node_hq_t> nodes(720);
  int rounds = 0, total = 0, good = 0;
  double dmin = 1e9, dmax = 0;
  const auto t0 = std::chrono::steady_clock::now();
  while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < secs) {
    size_t n = nodes.size();
    if (SL_IS_OK(drv->grabScanDataHq(nodes.data(), n, 120))) {
      drv->ascendScanData(nodes.data(), n);
      ++rounds;
      total += (int)n;
      for (size_t i = 0; i < n; ++i) {
        if (nodes[i].quality == 0 || (nodes[i].flag & SL_LIDAR_RESP_HQ_FLAG_SYNCBIT)) continue;
        ++good;
        const double d = nodes[i].dist_mm_q2 / 4.0;
        if (d > 0) { if (d < dmin) dmin = d; if (d > dmax) dmax = d; }
      }
    }
  }
  printf("LIDAR RESULT rounds=%d nodes=%d good=%d dist=[%.0f..%.0f]mm\n",
         rounds, total, good, dmin > 1e8 ? 0 : dmin, dmax);
  drv->stop();
  drv->setMotorSpeed(0);
  drv->disconnect();
  return good > 0 ? 0 : 4;
}
#endif

// --test-ort [model]：加载 ONNX 分割模型，对相机当前彩色帧（无相机则合成帧）跑一次推理
static int runOrtTest(const char* modelPath) {
  setvbuf(stdout, nullptr, _IONBF, 0);
  rgbd::Segmenter seg;
  std::string err;
  if (!seg.load(modelPath, &err)) { printf("ORT TEST load FAIL: %s\n", err.c_str()); return 2; }
  printf("ORT TEST load OK (input %d)\n", seg.inputSize());
  cv::Mat img;
  rgbd::OpenNI2Source src;
  std::string e2;
  if (src.open(&e2)) {
    auto t0 = std::chrono::steady_clock::now();
    rgbd::Frame f;
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < 3.0) {
      if (src.next(&f, 10) && !f.rgb.empty()) {
        const int rw = f.rgbWidth ? f.rgbWidth : f.width;
        const int rh = f.rgbHeight ? f.rgbHeight : f.height;
        img = cv::Mat(rh, rw, CV_8UC3, f.rgb.data()).clone();
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    src.close();
  }
  if (img.empty()) {
    img = cv::Mat(480, 640, CV_8UC3, cv::Scalar(90, 120, 150));
    printf("ORT TEST: 无相机帧，用合成图\n");
  }
  std::vector<rgbd::SegInstance> inst;
  const auto t1 = std::chrono::steady_clock::now();
  const bool ok = seg.run(img, &inst, &err);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count();
  printf("ORT TEST run ok=%d instances=%zu time=%.0fms err=%s\n", (int)ok, inst.size(), ms,
         err.c_str());
  for (size_t i = 0; i < inst.size() && i < 8; ++i)
    printf("  #%zu %s score=%.2f box=(%d,%d,%d,%d) mask %dx%d\n", i,
           inst[i].className.c_str(), inst[i].score, inst[i].box.x, inst[i].box.y,
           inst[i].box.width, inst[i].box.height, inst[i].mask.cols, inst[i].mask.rows);
  return ok ? 0 : 4;
}

// --test-record：录制→回放 数据往返一致性验收（F-04）
static int runRecordTest() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  const char* path = "acceptance_rec.rgbd";
  rgbd::OpenNI2Source src;
  std::string err;
  if (!src.open(&err)) { printf("REC open FAIL: %s\n", err.c_str()); return 2; }
  rgbd::Recorder rec;
  if (!rec.open(path)) { printf("REC file create FAIL\n"); src.close(); return 2; }
  int recorded = 0, withRgb = 0;
  rgbd::Frame first, last;
  auto t0 = std::chrono::steady_clock::now();
  while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < 3.0) {
    rgbd::Frame f;
    if (src.next(&f, 10)) {
      rec.write(f);
      if (!recorded) first = f;
      last = f;
      ++recorded;
      if (!f.rgb.empty()) ++withRgb;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  rec.close();
  src.close();
  std::error_code ec;
  const double mb = (double)std::filesystem::file_size(path, ec) / (1024 * 1024);
  printf("REC wrote frames=%d rgb=%d file=%.1fMB\n", recorded, withRgb, mb);

  rgbd::ReplaySource rp;
  rp.setPath(path);
  if (!rp.open(&err)) { printf("REPLAY open FAIL: %s\n", err.c_str()); return 3; }
  int back = 0;
  rgbd::Frame g;
  while (rp.next(&g, 0)) {
    if (back == 0) {
      const bool dimOk = g.width == first.width && g.height == first.height;
      const bool calOk = g.depthK.fx == first.depthK.fx && g.depthK.cx == first.depthK.cx;
      size_t dep = 0;
      for (auto d : g.depth_mm) if (d) ++dep;
      printf("REPLAY first: dim=%s calib=%s validDepth=%zu\n",
             dimOk ? "OK" : "MISMATCH", calOk ? "OK" : "MISMATCH", dep);
      if (!dimOk || !calOk) return 4;
    }
    ++back;
    if (back >= recorded) break;
  }
  rp.close();
  DeleteFileA(path);
  printf("REPLAY read back=%d/%d → %s\n", back, recorded, back >= recorded ? "ROUNDTRIP-OK" : "LOSSY");
  return back >= recorded ? 0 : 5;
}

// 无头采集测试：--test-uvc / --test-openni [秒数]
static int runHeadlessTest(int argc, char** argv) {
  setvbuf(stdout, nullptr, _IONBF, 0);  // 崩溃时不丢日志
  const bool uvc = std::string(argv[1]) == "--test-uvc";
  double secs = (argc > 2) ? std::atof(argv[2]) : 5.0;
  std::unique_ptr<ICameraSource> src;
  if (uvc) src = std::make_unique<UvcCameraSource>();
  else src = std::make_unique<OpenNI2Source>();
  std::string err;
  if (!src->open(&err)) { printf("TEST OPEN FAIL: %s\n", err.c_str()); return 2; }
  printf("TEST OPEN OK (%s)\n", src->name().c_str());
  int frames = 0, w0 = 0, h0 = 0, withRgb = 0, withDepth = 0;
  double fx0 = 0;
  auto t0 = std::chrono::steady_clock::now();
  BuildOptions opt; opt.voxel = 0.01;
  size_t cloudPts = 0;
  while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < secs) {
    Frame f;
    if (src->next(&f, 10)) {
      ++frames;
      if (!f.rgb.empty()) ++withRgb;
      if (!f.depth_mm.empty()) ++withDepth;
      if (!w0) { w0 = f.width; h0 = f.height; fx0 = f.depthK.fx; }
      if (!f.depth_mm.empty() && !cloudPts)
        cloudPts = buildCloud(f, opt)->size();
    }
  }
  printf("TEST RESULT frames=%d size=%dx%d rgb=%d depth=%d 首帧点数=%zu depthfx=%.1f\n",
         frames, w0, h0, withRgb, withDepth, cloudPts, fx0);
  src->close();
  return frames > 0 ? 0 : 3;
}

int main(int argc, char** argv) {
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--test-uvc" || a == "--test-openni") return runHeadlessTest(argc, argv);
    if (a == "--dump") {
      double secs = (argc > i + 1) ? std::atof(argv[i + 1]) : 3.0;
      const char* dir = (argc > i + 2) ? argv[i + 2] : "dump";
      return rgbd::runDump(dir, secs);
    }
    if (a == "--test-ort") {
      const char* mp = (argc > i + 1) ? argv[i + 1] : "models/yolov8n-seg.onnx";
      return runOrtTest(mp);
    }
    if (a == "--test-record") return runRecordTest();
#ifdef RPLIDAR_SDK_ENABLED
    if (a == "--test-lidar") return runLidarTest(argc, argv, i + 1);
#endif
  }

  const bool testGui = argc >= 2 && std::string(argv[1]) == "--test-gui";
  const bool testGuiOnni = argc >= 2 && std::string(argv[1]) == "--test-gui-openni";
  const bool testGuiFake = argc >= 2 && std::string(argv[1]) == "--test-gui-fake";
  int guiSec = 3;
  if ((testGui || testGuiOnni || testGuiFake) && argc >= 3) guiSec = std::atoi(argv[2]);
  const int guiMs = guiSec * 1000;

  logInit();  // GUI/压力测试模式：stdout 进 logs/app_*.log + 崩溃过滤器
  QSurfaceFormat::setDefaultFormat(QVTKOpenGLNativeWidget::defaultFormat());
  QApplication app(argc, argv);
  logf("APP start");  // 主题由 MainWindow 构造期按设置应用
  MainWindow w;
  w.setWindowTitle("RGBD Lab");
  if (testGui) return w.smokeUvc(guiMs) ? 0 : 4;
  if (testGuiOnni) return w.smokeOpenni(guiMs) ? 0 : 4;
  if (testGuiFake) return w.smokeFake(guiMs) ? 0 : 4;
  w.show();
  return app.exec();
}
