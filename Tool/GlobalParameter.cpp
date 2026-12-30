#include "GlobalParameter.h"

#include <QDir>

GlobalParameter* GlobalParameter::getInstance()
{
    static GlobalParameter instance;
    return &instance;
}

void GlobalParameter::resetDebugCount()
{
    debugParam.inputCount = 0;
    debugParam.processCount = 0;
    debugParam.displayCount = 0;
    debugParam.bTrackAndDetect    = false;
}

void GlobalParameter::allocateMemory()
{
    /// ?????????????
    imageYoloxQueue.clear();
    imageYoloxQueue.setMaxCount(1);
}

void GlobalParameter::loadConfigFile(QString path)
{
    if(!QFile(path).exists())
    {
        qDebug() << path << " file load error!";
        return;
    }
    QSettings set(path, QSettings::IniFormat);

    QStringList group = set.childGroups();
    if(group.size() < 3)
    {
        qDebug() << "load group error";
        return;
    }
    /// detect
    set.beginGroup("Detect");
    trackParam.thresh_conf = set.value("thresh_conf").toFloat();
    trackParam.thresh_nms = set.value("thresh_nms").toFloat();
    trackParam.detect_num = set.value("detect_num").toInt();
    set.endGroup();
    /// display
    set.beginGroup("Display");
    displayParam.VS_size.width = set.value("VS_width").toInt();
    displayParam.VS_size.height = set.value("VS_height").toInt();
    displayParam.IR_size.width = set.value("IR_width").toInt();
    displayParam.IR_size.height = set.value("IR_height").toInt();
    displayParam.IR_up_factor = set.value("IR_up_factor").toFloat();
    displayParam.IR_low_factor = set.value("IR_low_factor").toFloat();
    displayParam.fps = set.value("fps").toInt();
    displayParam.VS_cam_port = set.value("VS_cam_port").toInt();
    displayParam.small_win_size = set.value("small_win_size").toInt();
    displayParam.small_win_size1 = set.value("small_win_size").toInt();
    displayParam.small_win_pos = set.value("small_win_pos").toInt();
    set.endGroup();
    /// track
    set.beginGroup("Track");
    trackParam.trackGateSize.width = set.value("track_roi_width").toInt();
    trackParam.trackGateSize.height = set.value("track_roi_height").toInt();
    trackParam.thresh_lost = set.value("thresh_0").toDouble();
    trackParam.thresh_occlude = set.value("thresh_1").toDouble();
    trackParam.occlude_time = set.value("thresh_3").toInt();
    trackParam.sn = set.value("sn").toString();
    trackParam.use_scale = set.value("use_scale").toBool();
    //trackParam.detect_type = set.value("detect_type").toInt();
    set.endGroup();

}


void GlobalParameter::ControlConfigFile(QString path1)
{
    if(!QFile(path1).exists())
    {
        qDebug() << path1 << " file load error!";
        return;
    }
    QSettings set(path1, QSettings::IniFormat);

    QStringList group = set.childGroups();
    if(group.size() < 1)
    {
        qDebug() << "load group error";
        return;
    }
    /// control
    set.beginGroup("CCD_Control");
    controlParam.power_on = set.value("bCCDPowerOn").toBool();
    controlParam.acq_image = set.value("bAcquireImage").toBool();
    controlParam.pro_image = set.value("bImageProccess").toBool();
    controlParam.short_long = set.value("bShortAndLongExp").toBool();
    controlParam.twebit_image = set.value("bTwelveBitImage").toBool();
    controlParam.full_image = set.value("bFullImageScan").toBool();
    controlParam.TriggerMode = set.value("bTriggerMode").toString();
    controlParam.Register1208 = set.value("bRegister1208").toInt();
    controlParam.Timing = set.value("nTiming").toInt();
    controlParam.freq_image = set.value("nImageFreq").toString();
    controlParam.temp_set = set.value("fChipTempSet").toFloat();
    controlParam.nmbbh = set.value("nMBBH").toString();
    controlParam.nshbh = set.value("nSHBH").toString();
    controlParam.fix_exp_time = set.value("nFixExptime").toString();
    controlParam.short_exp_time = set.value("nShortExpTime").toString();
    controlParam.long_exp_time = set.value("nLongExptime").toString();
    controlParam.focusing = set.value("bFocusing").toBool();
    controlParam.saveIPD = set.value("bSaveIPD").toBool();
    controlParam.AutoThresTrad = set.value("bAutoThresTrad").toBool();
    controlParam.ThreshValue = set.value("nThreshValue").toString();
    controlParam.MinSizeW = set.value("nMinSizeW").toString();
    controlParam.MinSizeH = set.value("nMinSizeH").toString();
    controlParam.CDDPowerOn = set.value("bCDDPowerOn").toBool();
    controlParam.MBBH = set.value("nMBBH").toString();
    controlParam.SHBH = set.value("nSHBH").toString();
    controlParam.Pass = set.value("nPass").toString();
    controlParam.Temperature = set.value("fTemperature").toString();
    controlParam.Humidity = set.value("fHumidity").toString();
    controlParam.Pressure = set.value("fPressure").toString();
    controlParam.ShowImage = set.value("bShowImage").toBool();
    controlParam.FS = set.value("sFS").toFloat();
    controlParam.Numfailtri =set.value("nNumfailtri").toInt();
    controlParam.TempParama = set.value("fTempParama").toFloat();
    controlParam.TempParamb = set.value("fTempParamb").toFloat();
    controlParam.Comserialport = set.value("bComserialport").toBool();
    controlParam.TCPOPEN = set.value("bTCPOPEN").toBool();
    controlParam.m_TCPTuPort = set.value("TCPPORT").toInt();
    controlParam.m_UDPTuPort = set.value("UDPPORT").toInt();
    controlParam.udpAddr = set.value("TCPUDPADDRSTR").toString();
    controlParam.lAddr = set.value("LADDRSTR").toString();
    controlParam.m_lUDPTuPort = set.value("LUDPPORT").toInt();
    controlParam.qSerialPort = set.value("SERIALPORT").toString();
    controlParam.TestCameraState = set.value("STestCameraState").toString();
    controlParam.TestCameraBaud = set.value("nTestCameraBaud").toInt();
    controlParam.SerialPortdatalen = set.value("SERIALPORTDATALEN").toInt();
    controlParam.RTSPOPEN = set.value("bRTSPOPEN", true).toBool();
    controlParam.rtspPort = set.value("RTSPPORT", 8554).toInt();
    controlParam.rtspPath = set.value("RTSPPATH", QStringLiteral("Streaming/Channels/101")).toString();
    controlParam.rtspUser = set.value("RTSPUSER", QStringLiteral("admin")).toString();
    controlParam.rtspPassword = set.value("RTSPPASS", QStringLiteral("12345")).toString();
    controlParam.rtspHost = set.value("RTSPHOST", QString()).toString();
    controlParam.rtspFps = set.value("RTSPFPS", 25).toInt();
    trackParam.method = static_cast<TRACK_METHOD>(
        set.value("nTrackMethod", static_cast<int>(TRACK_CSRT_YOLOX)).toInt());
    servoXXTParam.enable = set.value("bServoGuideEnable", false).toBool();
    servoXXTParam.guideMode = set.value("nServoGuideMode", 0).toInt();
    servoXXTParam.devicePath =
        set.value("sServoGuideDevice", QStringLiteral("/dev/ttyAMA3")).toString();
    servoXXTParam.baudRate = set.value("nServoGuideBaud", 115200).toInt();
    servoXXTParam.reportHz = set.value("nServoGuideHz", 50).toInt();
    servoXXTParam.opticalCenterX = set.value("nOpticalCenterX", 0).toInt();
    servoXXTParam.opticalCenterY = set.value("nOpticalCenterY", 0).toInt();
    servoXXTParam.invertAzimuth = set.value("bInvertAzimuth", false).toBool();
    servoXXTParam.invertElevation = set.value("bInvertElevation", false).toBool();
    QHostAddress m_xingTuAddr = QHostAddress(controlParam.udpAddr);
    qDebug()<<"!!!!!!!!!!!!!!!"<<controlParam.m_TCPTuPort<<":"<<m_xingTuAddr;

    set.endGroup();
}

GlobalParameter::GlobalParameter()
{

    framebuffer=NULL;
    framebuffer=new char[1920*1080*3];
    memset(framebuffer,0,1920*1080*3);

    allocateMemory();

    /// ?????????
    memset((void*)&displayParam, 0, sizeof(DisplayParam));
    displayParam.imgScale.x = 1.0;
    displayParam.imgScale.y = 1.0;
    displayParam.imgSource = VISUAL;
    displayParam.imgSize = cv::Size2i(VS_WIDTH, VS_HEIGHT);
    displayParam.IR_size = cv::Size2i(IR_WIDTH, IR_HEIGHT);
    displayParam.VS_size = cv::Size2i(VS_WIDTH, VS_HEIGHT);
    displayParam.fps = 20;
    displayParam.IR_up_factor = 4.0f;
    displayParam.IR_low_factor = 1.0f;
    displayParam.VS_cam_port = 6;
    displayParam.small_win_pos = 1;
    /// ????????????
    trackParam.bManualSelect = false;
    trackParam.bAutoDetect2Track = false;
    trackParam.bChangeTrackGateSize = false;
    trackParam.searchGateSize = cv::Size2d(512,512);
    trackParam.trackGateSize = cv::Size2d(128, 128);
    trackParam.trackGateRoi = cv::Rect2d(0, 0, 0, 0); /// 20190720 wangzy
    trackParam.state = DETECT;
    trackParam.method = TRACK_CSRT_YOLOX;
    trackParam.detect_conf = 0.3;
    trackParam.thresh_lost = 0.1;
    trackParam.thresh_occlude = 0.15;
    trackParam.occlude_time = 10;
    trackParam.detect_num = 7;
    trackParam.thresh_conf = 0.3f;
    trackParam.thresh_nms = 0.2f;
    /* 19 字符，与 UI/main.cpp 中授权解析一致；需与 GlobalParameter.h 中 key 对应 MAC 匹配。
     * 0196-1986-0317-0011 -> 19:86:03:17:00:11（未读 config.ini 时避免误用 0000... 导致授权失败） */
    trackParam.sn = "0196-1986-0317-0011";
    trackParam.detect_type = 1;
    trackParam.bBlackDetect = false;
    trackParam.triggerRelation = 0x00;
    trackParam.bTriggerEnable = false;
    trackParam.bAutoThresTrad = true;
    trackParam.thresValueTrad = 127;
    trackParam.minSizeTrad = 5;
    trackParam.modeValueTradition = 0;
    trackParam.bTrackTradition = true;


    /// ????????????
    focusParam.image_h = 200;
    focusParam.image_w = 200;
    resetDebugCount();
    debugParam.bSaveRawFileOnceGrab = false;


    servoXXTParam.enable = false;
    servoXXTParam.guideMode = 0;
    servoXXTParam.devicePath = QStringLiteral("/dev/ttyAMA3");
    servoXXTParam.baudRate = 115200;
    servoXXTParam.reportHz = 50;

    /* 基线（与常见 control.ini 一致）；若随后加载 ini 会被覆盖。仅改 .h 关闭 ini 时，
     * ControlParam 成员默认值在 GlobalParameter.h 内已保证 ShowImage 等为真。 */
    controlParam.ShowImage = true;
    controlParam.TestCameraBaud = 115200;
    controlParam.qSerialPort = QStringLiteral("1");
    controlParam.RTSPOPEN = true;
    controlParam.rtspPort = 8554;
    controlParam.rtspPath = QStringLiteral("Streaming/Channels/101");
    controlParam.rtspUser = QStringLiteral("admin");
    controlParam.rtspPassword = QStringLiteral("12345");
    controlParam.rtspHost.clear();  // 空则自动取本机 IPv4
    controlParam.rtspFps = 25;
    controlParam.TestCameraState = QStringLiteral("AA1F040100000024");

#if GLOBALPARAMETER_LOAD_CFG_INI
    loadConfigFile("./cfg/config.ini");
#else
    qDebug() << "[GlobalParameter] config.ini loading disabled (GLOBALPARAMETER_LOAD_CFG_INI=0)";
#endif
    reloadControlIni();
    loadLastSession();
}

void GlobalParameter::reloadControlIni()
{
    ControlConfigFile(QStringLiteral("./cfg/control.ini"));
}

namespace {

/** sudo 启动时 HOME=/root，配置应落到实际操作者家目录，否则同事下次用普通用户打不开上次设置。 */
QString sessionHomeDir()
{
    const QByteArray sudoUser = qgetenv("SUDO_USER");
    if (!sudoUser.isEmpty()) {
        return QStringLiteral("/home/%1").arg(QString::fromLocal8Bit(sudoUser));
    }
    return QDir::homePath();
}

}  // namespace

QString GlobalParameter::lastSessionFilePath()
{
    const QString dir = sessionHomeDir() + QStringLiteral("/.config/QTracker_booster");
    QDir().mkpath(dir);
    return dir + QStringLiteral("/last_session.ini");
}

void GlobalParameter::loadLastSession()
{
    const QString path = lastSessionFilePath();
    if (!QFile::exists(path)) {
        qDebug() << "[Session] 无上次配置" << path;
        return;
    }
    QSettings s(path, QSettings::IniFormat);
    s.beginGroup(QStringLiteral("Camera"));
    const int w = s.value(QStringLiteral("ResolutionW"), cameraconfigParam.ResolutionW).toInt();
    const int h = s.value(QStringLiteral("ResolutionH"), cameraconfigParam.ResolutionH).toInt();
    const int mode = s.value(QStringLiteral("CameraLinkMode"), cameraconfigParam.CameraLinkMode).toInt();
    const int bit = s.value(QStringLiteral("ImageBit"), cameraconfigParam.ImageBit).toInt();
    const int tap = s.value(QStringLiteral("ImageTap"), cameraconfigParam.ImageTap).toInt();
    const int fmt = s.value(QStringLiteral("ImageFormat"), cameraconfigParam.ImageFormat).toInt();
    const int src = s.value(QStringLiteral("CaptureSource"), cameraconfigParam.CaptureSource).toInt();
    s.endGroup();
    if (w > 0) {
        cameraconfigParam.ResolutionW = w;
    }
    if (h > 0) {
        cameraconfigParam.ResolutionH = h;
    }
    if (mode >= 0 && mode <= 2) {
        cameraconfigParam.CameraLinkMode = mode;
    }
    if (bit >= 8 && bit <= 16) {
        cameraconfigParam.ImageBit = bit;
    }
    if (tap >= 1 && tap <= 10) {
        cameraconfigParam.ImageTap = tap;
    }
    if (fmt >= 0) {
        cameraconfigParam.ImageFormat = fmt;
    }
    if (src >= CaptureSourceCameraLink && src <= CaptureSourceSdi2) {
        cameraconfigParam.CaptureSource = src;
    }

    s.beginGroup(QStringLiteral("DataSave"));
    dataSaveRaw = s.value(QStringLiteral("SaveRaw"), false).toBool();
    s.endGroup();

    s.beginGroup(QStringLiteral("Track"));
    if (s.contains(QStringLiteral("Method"))) {
        trackParam.method = static_cast<TRACK_METHOD>(s.value(QStringLiteral("Method")).toInt());
    }
    s.endGroup();
    qDebug() << "[Session] 已恢复" << path
             << cameraconfigParam.ResolutionW << "x" << cameraconfigParam.ResolutionH
             << "tap" << cameraconfigParam.ImageTap
             << "bit" << cameraconfigParam.ImageBit
             << "mode" << cameraconfigParam.CameraLinkMode
             << "raw" << dataSaveRaw;
}

void GlobalParameter::saveLastSession() const
{
    const QString path = lastSessionFilePath();
    QSettings s(path, QSettings::IniFormat);
    s.beginGroup(QStringLiteral("Camera"));
    s.setValue(QStringLiteral("ResolutionW"), cameraconfigParam.ResolutionW);
    s.setValue(QStringLiteral("ResolutionH"), cameraconfigParam.ResolutionH);
    s.setValue(QStringLiteral("CameraLinkMode"), cameraconfigParam.CameraLinkMode);
    s.setValue(QStringLiteral("ImageBit"), cameraconfigParam.ImageBit);
    s.setValue(QStringLiteral("ImageTap"), cameraconfigParam.ImageTap);
    s.setValue(QStringLiteral("ImageFormat"), cameraconfigParam.ImageFormat);
    s.setValue(QStringLiteral("CaptureSource"), cameraconfigParam.CaptureSource);
    s.endGroup();
    s.beginGroup(QStringLiteral("DataSave"));
    s.setValue(QStringLiteral("SaveRaw"), dataSaveRaw);
    s.endGroup();
    s.beginGroup(QStringLiteral("Track"));
    s.setValue(QStringLiteral("Method"), static_cast<int>(trackParam.method));
    s.endGroup();
    s.sync();
}


GlobalParameter::~GlobalParameter()
{
    if(NULL != framebuffer)
    {
        delete framebuffer;
        framebuffer = NULL;
    }
}
