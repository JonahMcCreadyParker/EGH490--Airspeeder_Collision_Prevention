#include <QApplication>
#include <QComboBox>
#include <QCheckBox>
#include <QCloseEvent>
#include <QDateTime>
#include <QDockWidget>
#include <QFile>
#include <QFontDatabase>
#include <QFormLayout>
#include <QGroupBox>
#include <QImage>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QMainWindow>
#include <QMenuBar>
#include <QPainter>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSlider>
#include <QSplitter>
#include <QStatusBar>
#include <QTabWidget>
#include <QTimer>
#include <QToolBar>
#include <QVBoxLayout>
#include <csignal>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <rviz_common/visualization_frame.hpp>
#include <rviz_common/visualization_manager.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/logging.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
#include <rviz_rendering/render_window.hpp>

static volatile std::sig_atomic_t closing=0;
static void requestClose(int) {closing=1;}

class Video : public QLabel {
  QImage frame;
public:
  Video() {setMinimumSize(320,200);setAlignment(Qt::AlignCenter);
    setText("Waiting for camera\nStart the race with dashboard cameras enabled");
    setStyleSheet("background:#080e18;border:1px solid #243246;border-radius:8px;color:#7f94ac;");}
  void updateFrame(const QImage &image) {frame=image.copy();update();}
  void clearFrame(const QString &reason) {frame=QImage();setText(reason);update();}
  void paintEvent(QPaintEvent *event) override {
    if(frame.isNull()) {QLabel::paintEvent(event);return;}
    QPainter p(this);p.fillRect(rect(),QColor("#080e18"));
    auto size=frame.size();size.scale(this->size(),Qt::KeepAspectRatio);
    p.drawImage(QRect(QPoint((width()-size.width())/2,(height()-size.height())/2),size),frame);
  }
};

static QString val(QJsonObject object,QString key,QString unit="",int precision=2) {
  auto v=object.value(key);
  return v.isDouble()?QString::number(v.toDouble(),'f',precision)+unit:"—";
}
static QString vectorText(QJsonValue value) {
  auto a=value.toArray();if(a.size()!=3)return "—";
  return QString("%1 / %2 / %3").arg(a[0].toDouble(),0,'f',2)
      .arg(a[1].toDouble(),0,'f',2).arg(a[2].toDouble(),0,'f',2);
}
static void updateText(QPlainTextEdit *widget,const QString &text) {
  if(widget->toPlainText()==text)return;
  int scroll=widget->verticalScrollBar()->value();
  widget->setPlainText(text);widget->verticalScrollBar()->setValue(scroll);
}
static QGroupBox *card(QString title,QWidget *content) {
  auto box=new QGroupBox(title);auto layout=new QVBoxLayout(box);
  layout->setContentsMargins(12,20,12,12);layout->addWidget(content);return box;
}

class Dashboard : public QMainWindow {
  rclcpp::Node::SharedPtr node;
  rclcpp::Context::SharedPtr imageContext;
  rclcpp::Node::SharedPtr imageNode;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr telemetry;
  std::array<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr,3> images;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr controls;
  std::vector<std::shared_ptr<rviz_common::ros_integration::RosNodeAbstraction>> rvizNodes;
  std::vector<rviz_common::VisualizationFrame*> rvizFrames;
  Video *video;
  QComboBox *camera,*model,*envelopeModel;
  QSlider *inner,*middle;
  QLabel *regionLabel,*health,*cameraHealth;
  QLabel *controlStatus;
  QCheckBox *showLayers;
  QLabel *lifecycleText;
  QWidget *replayControls;
  QPushButton *replayPause;
  QSlider *replaySeek;
  QLabel *replayTime;
  bool shutdownRequested=false;
  QString previousLifecycle;
  QJsonArray trackBounds;
  std::array<QLabel*,4> numbers;
  std::array<QLabel*,2> vehicleText;
  std::array<QLabel*,2> envelopeText;
  QPlainTextEdit *riskText,*raceText,*connectionText,*events,*predictionText;
  QJsonObject latest;
  int selectedCamera=0;
  std::array<qint64,3> cameraArrival{};
  std::array<double,3> imagePeriodMs{};
  qint64 stateArrival=0;
  QString previousHealth;
  bool initializedControls=false;
public:
  Dashboard(QApplication *app,QString trackConfig,QString envelopeConfig) {
    node=std::make_shared<rclcpp::Node>("airspeeder_dashboard_ui");
    trackBounds=QJsonDocument::fromJson(qgetenv("AIRSPEEDER_TRACK_BOUNDS")).array();
    // Bulk image data and camera-bridge discovery use a separate DDS domain.
    // Keep them out of the PX4 telemetry / simulation-clock participants.
    rclcpp::InitOptions imageOptions;
    bool domainSet=false;auto videoDomain=qEnvironmentVariableIntValue("AIRSPEEDER_VIDEO_DOMAIN",&domainSet);
    imageOptions.set_domain_id(domainSet?videoDomain:42);
    imageOptions.auto_initialize_logging(false);
    imageContext=std::make_shared<rclcpp::Context>();
    imageContext->init(0,nullptr,imageOptions);
    imageNode=std::make_shared<rclcpp::Node>("airspeeder_dashboard_video",
      rclcpp::NodeOptions().context(imageContext));
    controls=node->create_publisher<std_msgs::msg::String>("/airspeeder/dashboard/control",10);
    setWindowTitle("Airspeeder • Race Observatory");resize(1560,1000);
    setStyleSheet(
      "QMainWindow,QWidget{background:#0d1522;color:#e6edf7;font-family:'DejaVu Sans';font-size:12px;}"
      "QGroupBox{border:1px solid #26354a;border-radius:10px;margin-top:10px;font-size:13px;font-weight:600;}"
      "QGroupBox::title{subcontrol-origin:margin;left:14px;padding:0 5px;color:#a7bdd5;}"
      "QComboBox,QPushButton{background:#1c2b40;border:1px solid #354b64;border-radius:5px;padding:7px 12px;}"
      "QPushButton:hover{background:#28415e;}QComboBox::drop-down{border:0;width:20px;}"
      "QPlainTextEdit{background:#101d2d;border:0;border-radius:6px;padding:8px;selection-background-color:#255c83;}"
      "QTabWidget::pane{border:0;}QTabBar::tab{background:#142237;padding:9px 12px;color:#91a9c3;}"
      "QTabBar::tab:selected{background:#243a54;color:#6ed9f3;}"
      "QSlider::groove:horizontal{height:5px;background:#2a3b50;border-radius:2px;}"
      "QSlider::handle:horizontal{background:#6ed9f3;width:15px;margin:-5px 0;border-radius:7px;}"
      "QSplitter::handle{background:#26354a;}QScrollBar:vertical{width:8px;background:#111e2f;}"
      "QScrollBar::handle:vertical{background:#3a526d;min-height:20px;border-radius:4px;}");
    auto central=new QWidget;auto layout=new QVBoxLayout(central);layout->setSpacing(10);
    layout->setContentsMargins(18,14,18,10);setCentralWidget(central);
    auto header=new QHBoxLayout;
    auto brand=new QLabel("AIRSPEEDER  /  RACE OBSERVATORY");
    brand->setStyleSheet("font-size:20px;font-weight:700;letter-spacing:2px;");
    header->addWidget(brand);header->addStretch();
    health=new QLabel("●  WAITING FOR LIVE DATA");health->setStyleSheet("color:#a3b2c6;");
    header->addWidget(health);header->addSpacing(20);
    header->addWidget(new QLabel("Predictor"));
    model=new QComboBox;model->addItems({"CV","CA","CT"});header->addWidget(model);
    header->addWidget(new QLabel("Envelope"));
    envelopeModel=new QComboBox;envelopeModel->addItems({"Directional motion","Symmetric baseline"});
    header->addWidget(envelopeModel);
    auto fitLap=new QPushButton("Fit lap");
    fitLap->setToolTip("Fit the entire lap to the top-down pane, keeping north up");
    header->addWidget(fitLap);
    connect(fitLap,&QPushButton::clicked,this,[this]{fitTrack();});
    layout->addLayout(header);
    bool replayMode=qEnvironmentVariable("AIRSPEEDER_DASHBOARD_MODE")=="replay";
    auto subtitle=new QLabel(replayMode?
      "RECORDED RACE  •  Fresh OGRE images  •  Recorded XYZ / reconstructed yaw  •  No PX4 or aircraft physics":
      "Live race monitoring  •  Positions → prediction → pair risk → layered envelopes");
    subtitle->setStyleSheet("color:#8ba1bb;font-size:11px;");layout->addWidget(subtitle);
    lifecycleText=new QLabel("Preparing application services…");
    lifecycleText->setStyleSheet("color:#8ba1bb;font-size:11px;");layout->addWidget(lifecycleText);
    replayControls=new QWidget;auto replayRow=new QHBoxLayout(replayControls);
    replayRow->setContentsMargins(0,0,0,0);
    replayPause=new QPushButton("Pause");auto restart=new QPushButton("Restart");
    replaySeek=new QSlider(Qt::Horizontal);replaySeek->setRange(0,1000);
    replayTime=new QLabel("Waiting for recorded timeline");
    replayRow->addWidget(replayPause);replayRow->addWidget(restart);
    replayRow->addWidget(replaySeek,1);replayRow->addWidget(replayTime);
    replayControls->setVisible(replayMode);layout->addWidget(replayControls);
    auto replaySend=[this](QJsonObject value) {
      std_msgs::msg::String msg;
      msg.data=QJsonDocument(value).toJson(QJsonDocument::Compact).toStdString();controls->publish(msg);
    };
    connect(replayPause,&QPushButton::clicked,this,[this,replaySend] {
      replaySend(QJsonObject{{"replay_paused",!latest["replay"].toObject()["paused"].toBool()}});
    });
    connect(restart,&QPushButton::clicked,this,[replaySend] {replaySend(QJsonObject{{"replay_restart",true}});});
    connect(replaySeek,&QSlider::sliderReleased,this,[this,replaySend] {
      auto r=latest["replay"].toObject();
      double t=r["start_s"].toDouble()+replaySeek->value()/1000.*(r["end_s"].toDouble()-r["start_s"].toDouble());
      replaySend(QJsonObject{{"replay_seek_s",t}});
    });
    auto cards=new QHBoxLayout;
    QStringList titles={"3D separation","CV closest approach · 2 s","Envelope entry","Telemetry"};
    for(int i=0;i<4;++i) {
      numbers[i]=new QLabel("—");numbers[i]->setStyleSheet(
        "font-size:24px;font-weight:600;color:"+QString(i==0?"#6ed9f3":"#e6edf7")+";");
      cards->addWidget(card(titles[i],numbers[i]));
    }layout->addLayout(cards);
    auto vertical=new QSplitter(Qt::Vertical);auto top=new QSplitter(Qt::Horizontal);
    auto cameraPane=new QWidget;auto cameraLayout=new QVBoxLayout(cameraPane);
    cameraLayout->setContentsMargins(0,0,0,0);
    auto cameraRow=new QHBoxLayout;camera=new QComboBox;
    camera->addItems({"Vehicle 1 · First-person","Vehicle 2 · First-person","External · Follow vehicle 1"});
    cameraRow->addWidget(camera);cameraHealth=new QLabel("NO IMAGE");
    cameraHealth->setStyleSheet("color:#8ba1bb;");cameraRow->addStretch();cameraRow->addWidget(cameraHealth);
    cameraLayout->addLayout(cameraRow);video=new Video;cameraLayout->addWidget(video,1);
    top->addWidget(card("CAMERA",cameraPane));
    top->addWidget(card("TRACK · measured trails, predictions & envelopes",
                        makeRviz(app,trackConfig,"dashboard_track")));
    top->setSizes({900,600});vertical->addWidget(top);
    auto bottom=new QSplitter(Qt::Horizontal);
    auto envelopePane=new QWidget;auto envelopeLayout=new QVBoxLayout(envelopePane);
    envelopeLayout->setContentsMargins(0,0,0,0);
    envelopeLayout->addWidget(makeRviz(app,envelopeConfig,"dashboard_envelopes"),1);
    auto envelopeSummaries=new QHBoxLayout;
    for(int i=0;i<2;++i) {
      envelopeText[i]=new QLabel(QString("Vehicle %1 · waiting for observations").arg(i+1));
      envelopeText[i]->setStyleSheet(QString("color:%1;font-size:11px;").arg(i?"#ffb36b":"#6ed9f3"));
      envelopeSummaries->addWidget(envelopeText[i]);
    }
    envelopeLayout->addLayout(envelopeSummaries);
    auto sliders=new QHBoxLayout;
    inner=new QSlider(Qt::Horizontal);middle=new QSlider(Qt::Horizontal);
    inner->setRange(1,49);middle->setRange(26,99);inner->setValue(25);middle->setValue(50);
    sliders->addWidget(new QLabel("Inner"));sliders->addWidget(inner);
    sliders->addSpacing(16);sliders->addWidget(new QLabel("Middle"));sliders->addWidget(middle);
    envelopeLayout->addLayout(sliders);
    regionLabel=new QLabel("0–25%  /  25–50%  /  50–100% · radial boundaries");
    regionLabel->setStyleSheet("color:#a8b9cc;");
    auto layerActions=new QHBoxLayout;layerActions->addWidget(regionLabel,1);
    showLayers=new QCheckBox("Layers");showLayers->setChecked(true);layerActions->addWidget(showLayers);
    auto resetLayers=new QPushButton("Reset 25 / 50");layerActions->addWidget(resetLayers);
    auto saveLayers=new QPushButton("Save defaults");layerActions->addWidget(saveLayers);
    envelopeLayout->addLayout(layerActions);
    controlStatus=new QLabel;controlStatus->setStyleSheet("color:#8298b4;font-size:10px;");
    envelopeLayout->addWidget(controlStatus);
    bottom->addWidget(card("ENVELOPES · stationary vehicles / identical metre scale",envelopePane));
    auto tabs=new QTabWidget;
    auto vehicles=new QWidget;auto vbox=new QVBoxLayout(vehicles);
    for(int i=0;i<2;++i) {vehicleText[i]=new QLabel("Waiting for telemetry");
      vehicleText[i]->setWordWrap(true);vehicleText[i]->setTextInteractionFlags(Qt::TextSelectableByMouse);
      vbox->addWidget(card(QString("VEHICLE %1").arg(i+1),vehicleText[i]));}
    vbox->addStretch();tabs->addTab(vehicles,"Vehicles");
    auto tab=[&](QString name){auto text=new QPlainTextEdit;text->setReadOnly(true);
      text->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));tabs->addTab(text,name);return text;};
    riskText=tab("Risk & layers");raceText=tab("Race");predictionText=tab("Prediction error");
    connectionText=tab("Connections");events=tab("Events");
    events->setMaximumBlockCount(150);bottom->addWidget(card("TELEMETRY & RESEARCH",tabs));
    bottom->setSizes({900,600});vertical->addWidget(bottom);vertical->setSizes({430,440});
    layout->addWidget(vertical,1);
    auto footer=new QLabel("EXPERIMENTAL ENVELOPES  •  Layer colors identify geometry, not calibrated advisory levels  •  Live monitoring only");
    footer->setStyleSheet("color:#8298b4;font-size:10px;");layout->addWidget(footer);
    telemetry=node->create_subscription<std_msgs::msg::String>("/airspeeder/dashboard/state",10,
      [this](std_msgs::msg::String::ConstSharedPtr msg){
        auto document=QJsonDocument::fromJson(QByteArray::fromStdString(msg->data));
        if(!document.isObject())return;latest=document.object();
        stateArrival=QDateTime::currentMSecsSinceEpoch();updateTelemetry();
      });
    const std::array<std::string,3> sources{"vehicle_1","vehicle_2","external"};
    for(int i=0;i<3;++i) {
      images[i]=imageNode->create_subscription<sensor_msgs::msg::Image>(
        "/airspeeder/camera/"+sources[i]+"/image",rclcpp::SensorDataQoS().keep_last(1),
        [this,i](sensor_msgs::msg::Image::ConstSharedPtr msg) {
          if(i!=selectedCamera)return;
          auto format=QImage::Format_Invalid;
          if(msg->encoding=="rgb8")format=QImage::Format_RGB888;
          if(msg->encoding=="bgr8")format=QImage::Format_BGR888;
          if(msg->encoding=="rgba8")format=QImage::Format_RGBA8888;
          if(format==QImage::Format_Invalid||msg->data.size()<size_t(msg->step)*msg->height)return;
          QImage image(msg->data.data(),msg->width,msg->height,msg->step,format);
          video->updateFrame(image);
          auto arrival=QDateTime::currentMSecsSinceEpoch();
          if(cameraArrival[i]) {
            double period=arrival-cameraArrival[i];
            imagePeriodMs[i]=imagePeriodMs[i]>.1?.8*imagePeriodMs[i]+.2*period:period;
          }
          cameraArrival[i]=arrival;
          auto timeLabel=qEnvironmentVariable("AIRSPEEDER_DASHBOARD_MODE")=="replay"?"render t":"t";
          cameraHealth->setText(QString("%1 × %2  ·  %3 fps  ·  "+QString(timeLabel)+" %4 s").arg(msg->width).arg(msg->height)
            .arg(imagePeriodMs[i]>.1?1000/imagePeriodMs[i]:0.,0,'f',1)
            .arg(msg->header.stamp.sec+msg->header.stamp.nanosec/1e9,0,'f',2));
        });
    }
    connect(camera,qOverload<int>(&QComboBox::currentIndexChanged),this,[this](int i) {
      selectedCamera=i;cameraArrival[i]=0;imagePeriodMs[i]=0;video->clearFrame("Waiting for selected camera");
      cameraHealth->setText("WAITING");});
    auto send=[this] {
      inner->blockSignals(true);middle->blockSignals(true);
      inner->setMaximum(middle->value()-1);middle->setMinimum(inner->value()+1);
      inner->blockSignals(false);middle->blockSignals(false);
      regionLabel->setText(QString("0–%1%  /  %1–%2%  /  %2–100% · radial boundaries")
                          .arg(inner->value()).arg(middle->value()));
      QJsonObject object{{"model",model->currentText()},{"inner_percent",inner->value()},
                         {"envelope_model",envelopeModel->currentIndex()==0?"directional":"symmetric"},
                         {"middle_percent",middle->value()},{"camera_index",selectedCamera},
                         {"show_layers",showLayers->isChecked()}};
      std_msgs::msg::String msg;msg.data=QJsonDocument(object).toJson(QJsonDocument::Compact).toStdString();
      controls->publish(msg);
    };
    connect(inner,&QSlider::valueChanged,this,[send](int){send();});
    connect(middle,&QSlider::valueChanged,this,[send](int){send();});
    connect(model,&QComboBox::currentTextChanged,this,[send](QString){send();});
    connect(envelopeModel,qOverload<int>(&QComboBox::currentIndexChanged),this,[send](int){send();});
    connect(camera,qOverload<int>(&QComboBox::currentIndexChanged),this,[send](int){send();});
    connect(showLayers,&QCheckBox::toggled,this,[send](bool){send();});
    connect(resetLayers,&QPushButton::clicked,this,[this,send] {
      inner->blockSignals(true);middle->blockSignals(true);
      inner->setRange(1,98);middle->setRange(2,99);inner->setValue(25);middle->setValue(50);
      inner->blockSignals(false);middle->blockSignals(false);send();
    });
    connect(saveLayers,&QPushButton::clicked,this,[this] {
      std_msgs::msg::String msg;msg.data="{\"save_layers\":true}";controls->publish(msg);
    });
    auto timer=new QTimer(this);
    connect(timer,&QTimer::timeout,this,[this] {
      if(closing) {QApplication::quit();return;}
      rclcpp::spin_some(node);
      rclcpp::spin_some(imageNode);
      auto now=QDateTime::currentMSecsSinceEpoch();
      if(!stateArrival||now-stateArrival>1500) {
        health->setText("●  MONITOR OFFLINE");numbers[3]->setText("No feed");
        for(int i=0;i<3;++i)numbers[i]->setText("—");
        updateText(riskText,"Observer feed unavailable. Risk results are stale.");
      }
      if(!cameraArrival[selectedCamera]||now-cameraArrival[selectedCamera]>1500) {
        cameraHealth->setText("NO FRESH IMAGE");
        video->clearFrame("No fresh camera image\nEnable dashboard cameras in the race launcher");
      }
    });timer->start(15);
    QTimer::singleShot(750,this,[this]{fitTrack();});
  }

  void fitTrack() {
    if(trackBounds.size()!=4||rvizFrames.empty())return;
    auto frame=rvizFrames.front();auto window=frame->getRenderWindow();
    double left=trackBounds[0].toDouble(),bottom=trackBounds[1].toDouble();
    double right=trackBounds[2].toDouble(),top=trackBounds[3].toDouble();
    if(right<=left||top<=bottom||window->width()<40||window->height()<40)return;
    // A 20 m world margin on each side covers the 15 m band and enlarged
    // vehicle glyphs; a small pixel border keeps the full lap off the edge.
    double scale=std::min((window->width()-8.)/(right-left+40.),
                          (window->height()-8.)/(top-bottom+40.));
    auto view=frame->getManager()->getViewManager()->getCurrent();
    if(!view)return;
    view->subProp("X")->setValue((left+right)/2.);
    view->subProp("Y")->setValue((bottom+top)/2.);
    view->subProp("Angle")->setValue(0.);
    view->subProp("Scale")->setValue(scale);
    RCLCPP_INFO(node->get_logger(),"Full-lap framing: %dx%d px, scale %.4f px/m",
                window->width(),window->height(),scale);
  }

  QWidget *makeRviz(QApplication *app,QString config,std::string name) {
    auto abstraction=std::make_shared<rviz_common::ros_integration::RosNodeAbstraction>(name);
    rvizNodes.push_back(abstraction);
    auto frame=new rviz_common::VisualizationFrame(abstraction,this);
    frame->setWindowFlags(Qt::Widget);frame->setApp(app);frame->setSplashPath("");
    frame->initialize(abstraction,config);frame->setHideButtonVisibility(false);
    frame->menuBar()->hide();frame->statusBar()->hide();
    for(auto dock:frame->findChildren<QDockWidget*>())dock->hide();
    for(auto bar:frame->findChildren<QToolBar*>())bar->hide();
    rvizFrames.push_back(frame);
    frame->setMinimumSize(300,200);return frame;
  }
  void updateTelemetry() {
    if(!initializedControls&&latest["settings"].isObject()) {
      envelopeModel->blockSignals(true);
      envelopeModel->setCurrentIndex(latest["settings"].toObject()["envelope_model"].toString()=="directional"?0:1);
      envelopeModel->blockSignals(false);
      auto fractions=latest["settings"].toObject()["layer_fractions"].toArray();
      if(fractions.size()==3) {
        int a=qRound(fractions[0].toDouble()*100),b=qRound(fractions[1].toDouble()*100);
        inner->blockSignals(true);middle->blockSignals(true);
        inner->setRange(1,98);middle->setRange(2,99);
        inner->setValue(a);middle->setValue(b);
        inner->setMaximum(b-1);middle->setMinimum(a+1);
        inner->blockSignals(false);middle->blockSignals(false);
        showLayers->blockSignals(true);
        showLayers->setChecked(latest["settings"].toObject()["show_layers"].toBool(true));
        showLayers->blockSignals(false);
        regionLabel->setText(QString("0–%1%  /  %1–%2%  /  %2–100% · radial boundaries").arg(a).arg(b));
        initializedControls=true;
      }
    }
    auto status=latest["status"].toString("WAITING");
    bool replayMode=latest["source"].toString()=="replay";
    if(replayMode&&latest["replay"].isObject()) {
      auto r=latest["replay"].toObject();double start=r["start_s"].toDouble(),end=r["end_s"].toDouble(),t=r["time_s"].toDouble();
      replayPause->setText(r["paused"].toBool()?"Play":"Pause");
      if(!replaySeek->isSliderDown()&&end>start)replaySeek->setValue(qRound(1000*(t-start)/(end-start)));
      replayTime->setText(QString("Recorded t %1 s  ·  %2 / %3 s").arg(t,0,'f',2).arg(t-start,0,'f',1).arg(end-start,0,'f',1));
    }
    controlStatus->setText(shutdownRequested?(replayMode?"Stopping replay — this window will close automatically.":
                                                            "Landing before shutdown — this window will close automatically.")
                                            :latest["control_status"].toString());
    auto lifecycle=latest["lifecycle"].toObject()["message"].toString();
    lifecycleText->setText(lifecycle);
    if(lifecycle!=previousLifecycle) {
      events->appendPlainText(QDateTime::currentDateTime().toString("HH:mm:ss")+"  "+lifecycle);
      previousLifecycle=lifecycle;
    }
    health->setText("●  "+status);
    health->setStyleSheet(status=="LIVE"||status=="REPLAY"?"color:#5ed5af;":"color:#a3b2c6;");
    bool available=latest["risk"].isObject();
    numbers[3]->setText(status);
    if(status!=previousHealth) {events->appendPlainText(
      QDateTime::currentDateTime().toString("HH:mm:ss")+"  "+status);previousHealth=status;}
    auto vehicles=latest["vehicles"].toArray();
    for(int i=0;i<2;++i) {
      auto v=(i<vehicles.size()?vehicles.at(i):QJsonValue()).toObject();
      vehicleText[i]->setText(QString("Position XYZ   %1 m\nVelocity XYZ   %2 m/s\n"
        "Speed  %3    |    Sample  %4\nMode  %5    |    Armed  %6\n%7")
        .arg(vectorText(v["position"])).arg(vectorText(v["velocity"]))
        .arg(val(v,"speed_mps"," m/s")).arg(val(v,"sample_time_s"," s"))
        .arg(v["mode"].toString("—")).arg(v["armed"].isBool()?(v["armed"].toBool()?"YES":"NO"):"—")
        .arg(v["state"].toString("Waiting")));
    }
    updateText(connectionText,latest["connections"].toString());
    updateText(raceText,latest["race_text"].toString("Waiting for the live race controller"));
    updateText(predictionText,latest["prediction_text"].toString("Waiting for future observations"));
    if(!available) {
      for(int i=0;i<3;++i)numbers[i]->setText("—");
      for(auto label:envelopeText)label->setText("Envelope unavailable · waiting for valid data");
      updateText(riskText,latest["reason"].toString("Waiting for valid, aligned observations."));return;
    }
    auto risk=latest["risk"].toObject();auto cpa=risk["cv_cpa"].toObject();
    numbers[0]->setText(val(latest,"separation_m"," m"));
    numbers[1]->setText(val(cpa,"window_dcpa"," m"));
    auto heading=latest["envelope"].toObject();
    auto perVehicle=heading["per_vehicle"].toArray();
    for(int i=0;i<perVehicle.size()&&i<2;++i) {
      auto v=perVehicle[i].toObject();
      QString dimensions="L/W/Z "+vectorText(v["issue_semi_axes_m"])+" m";
      auto extents=v["issue_extents_m"].toArray();
      if(extents.size()==6)dimensions=QString("F/R %1/%2 · Left/right %3/%4 m")
        .arg(extents[0].toDouble(),0,'f',2).arg(extents[1].toDouble(),0,'f',2)
        .arg(extents[2].toDouble(),0,'f',2).arg(extents[3].toDouble(),0,'f',2);
      envelopeText[i]->setText(QString("V%1 · %2\nRegion %3  ·  entry %4")
        .arg(i+1).arg(dimensions)
        .arg(v["current_layer"].isDouble()?QString::number(v["current_layer"].toInt()):"outside")
        .arg(v["first_entry_s"].isDouble()?val(v,"first_entry_s"," s"):"none in 2 s"));
    }
    numbers[2]->setText(heading["first_entry_s"].isDouble()
      ?val(heading,"first_entry_s"," s"):"No entry");
    updateText(riskText,latest["risk_text"].toString());
  }
  void closeEvent(QCloseEvent *event) override {
    if(qEnvironmentVariableIsSet("AIRSPEEDER_GUI_OWNS_SIM")&&!closing) {
      if(!shutdownRequested) {
        shutdownRequested=true;
        std_msgs::msg::String msg;msg.data="{\"action\":\"shutdown\"}";controls->publish(msg);
        lifecycleText->setText(qEnvironmentVariable("AIRSPEEDER_DASHBOARD_MODE")=="replay"?
          "Stopping recorded replay and renderer…":"Landing vehicles and shutting down background services…");
      }
      event->ignore();return;
    }
    QMainWindow::closeEvent(event);
  }
  void savePreview(QString path) {
    // Native Ogre child windows are not included by QWidget::grab().
    // Capture their own render targets and composite only this application's panes.
    for(size_t i=0;i<rvizFrames.size();++i)
      rvizFrames[i]->getRenderWindow()->captureScreenShot((path+QString(".pane%1.png").arg(i)).toStdString());
    QTimer::singleShot(400,[this,path] {
      auto picture=grab();QPainter painter(&picture);
      for(size_t i=0;i<rvizFrames.size();++i) {
        auto window=rvizFrames[i]->getRenderWindow();
        QImage image(path+QString(".pane%1.png").arg(i));
        if(!image.isNull())painter.drawImage(QRect(mapFromGlobal(window->mapToGlobal(QPoint(0,0))),
                                                   window->size()),image);
      }
      painter.end();picture.save(path);QApplication::quit();
    });
  }
};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT,requestClose);std::signal(SIGTERM,requestClose);
  auto quiet=[](const std::string &,const std::string &,size_t){};
  auto warning=[](const std::string &msg,const std::string &,size_t){fprintf(stderr,"%s\n",msg.c_str());};
  rviz_common::set_logging_handlers(quiet,quiet,warning,warning);
  rviz_common::install_rviz_rendering_log_handlers();
  QApplication app(argc,argv);
  if(argc<3) {fprintf(stderr,"Expected track and envelope RViz config paths\n");return 2;}
  int result;
  {
    Dashboard window(&app,argv[1],argv[2]);window.show();
    if(qEnvironmentVariableIsSet("AIRSPEEDER_GUI_SCREENSHOT")) {
      bool delayValid=false;
      int delay=qEnvironmentVariableIntValue("AIRSPEEDER_GUI_SCREENSHOT_DELAY_MS",&delayValid);
      QTimer::singleShot(delayValid?qBound(0,delay,60000):5000,[&] {
        window.savePreview(qEnvironmentVariable("AIRSPEEDER_GUI_SCREENSHOT"));
      });
    }
    result=app.exec();
  }
  rclcpp::shutdown();return result;
}
