#pragma once
// 新版 MSVC 对 Qt5 容器比较用到的 stdext::checked_array_iterator 报 STL4043(C4996)。
// 这里在包含任何 Qt/STL 头之前定义安静宏，效果等同于在项目属性里加预处理器定义。
#ifndef _SILENCE_STDEXT_ARR_ITERS_DEPRECATION_WARNING
#  define _SILENCE_STDEXT_ARR_ITERS_DEPRECATION_WARNING
#endif


#include <QtWidgets/QMainWindow>
#include "ui_PolePieceMeasureWin.h"
#include "CallOneTimes.h"
#include "CallOneTimes_B.h"
#include <qmutex.h>
#include <QTextStream>
#include <QSettings>
#include <algorithm>
#include <numeric>
#include <atomic>
#include <QtCharts/qsplineseries.h>
#include <QtSerialPort/qserialport.h>
#include <QTcpSocket>
#include <QTimer>
#include <QtCharts/QChartView >
#include <QInputDialog >

#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/features/principal_curvatures.h>
#include <pcl/common/pca.h>
#include <pcl/common/transforms.h>
#include <vector>
#include <cmath>
#include <QVTKOpenGLNativeWidget.h>
#include <vtkRenderer.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkSmartPointer.h>  // VTK的智能指针
#include <vtkRenderWindow.h>  // 渲染窗口类
#include <vtkAxesActor.h>  // VTK的坐标轴显示类
//表格显示
#include <QtCharts/QLineSeries>
#include <QtCharts/QChart>
#include <QtCharts/QValueAxis>
#include <QScatterSeries>
#include <QMouseEvent>
#include <QDebug>
#include <QRandomGenerator>
//登录窗口
#include "subwindow.h"
#include "ui_subwindow.h"
#include <QCryptographicHash>
#include "login.h"
#include "ui_login.h"
#include "Communicate.h"
#include "ui_Communicate.h"
#include "Communication.h"//通信与PLC通信

//折线图显示窗口
#include "ZoomChartView.h"
#include <QtCharts/QLegend>
#include <QVector>
#include <QPointF>
#include <QGraphicsTextItem>
//数学计算
#include <QtMath>
#include <QJsonParseError>
#include <QJsonObject>
#include <QJsonDocument>
#include <QDir>
#include <QFileInfo>
#include <QSignalBlocker>

#include <QFile>
#include "DataExcel.h"
#include "ui_DataExcel.h"
#include "Work.h"
  QT_CHARTS_USE_NAMESPACE
 // mainwindow.h
QT_BEGIN_NAMESPACE
namespace Ui { class PolePieceMeasureWinClass; };
QT_END_NAMESPACE

class PolePieceMeasureWin : public QMainWindow
{
    Q_OBJECT

public:
    PolePieceMeasureWin(QWidget *parent = nullptr);
    ~PolePieceMeasureWin();

    bool m_startSignalHandled_A = false;  // 标志位，初始未处理
    bool m_endSignalHandled_A = false;  // 结束信号已处理
    bool m_startSignalHandled_B = false;  // 标志位，初始未处理
    bool m_endSignalHandled_B = false;  // 结束信号已处理
    int teset = 0;
	quint16 check_times = 0;
    bool m_commDialogInited = false;//首次点击
    bool m_commDialogInited1 = false;//首次点击
    bool m_commDialogInited2 = false;//首次点击
    bool m_commDialogInited3 = false;//首次点击
    bool m_commDialogInited4 = false;//首次点击
	bool send2DVisionCommand(const QString& command);
    int SaveCloudDays = 2;
    int SaveCloudDays_B = 2;
     hgHMI_ProgressBar* m_ProgressBar = nullptr; 
    hgHMI_labelLED* labelledCAM_A = nullptr;
    hgHMI_labelLED* labelledCAM_B = nullptr;
    hgHMI_labelLED* labelledHMI = nullptr;
    hgHMI_labelLED* labelledPLC = nullptr;
    Communication *plc = nullptr;

    int CPK_WINDOW = 5;
    int CPK_STATS_MAX = 20; //100;/*参与计算:n=最近 30~100个样本。满30个才开始计算第一个Cpk，之后每测一件用「截至当前的全部样本」重算，累计到100
   // 后保持最近100 个样本滚动计算。
       // 图上显示 : 只画最近5个cpk值(cPK_WINDow = 5)，显示数量和计算样本数是分开的。*/
    int CPK_MIN_SAMPLES = 10; //30;
    bool calcCpk(const QVector<QPointF>& data,double usl, double lsl,double& outMean, double& outSigma, double& outCpk);
    QVector<QPointF> lastWindow(const QVector<QPointF>& v) const;
    void Zhuanmenyonglaiceshi();
    void closeEvent(QCloseEvent* event);
    void PrepareForShutdown();//关闭前停止线程并断开信号，避免窗口销毁后仍回调界面
    std::atomic_bool m_isClosing{ false };//程序正在关闭（日志等界面操作用它提前返回）
    void  exportToCSV();//将表格数据导出为CSV文件

    void  InitScanTab();
    void  DestroyScanTab();

    QString iniPath = QStringLiteral("./DepthMeasureSetting.ini");
    std::vector<int> ID_SELECT;
    int num_measure_A = 0;   
    QVector<QPointF> depth_data1;
    QVector<QPointF> depth_data1_min;
    QVector<QPointF> depth_data1_max;
    QVector<QPointF> cpk_depth_data1;
    QVector<QPointF> width_data1;
    QVector<QPointF> width_data1_min;
    QVector<QPointF> width_data1_max;
    QVector<QPointF> cpk_width_data1;
     // 添加自定义点，颜色绿色，半径8
    QVector<QPointF> customPts;
    QVector<QPointF> customPts_bottom;

     bool RightMostIndex = false;//右边点
     bool LeftMostIndex = false;//左边点
 public:
    CallOneTimes *_callOneTimes = nullptr;
    CallOneTimes_B *_callOneTimes_B = nullptr;
    void   updateRecord(QString _str);//显示日志
    void  RecordData(QString _str, int level=1);

    void   insertAtTop(QTextEdit* textEdit, const QString& text);//将文本插入到顶部
    void   CreateWorkDir(QString mainDir);//创建工作目录
    QString CreateOkNgTimeDir(const QString& mainPath,bool isOK);//创建 年月日/OK|NG/时刻 目录
    void deleteOldDateDir(const QString& mainPath, int daysToKeep);//删除主文件夹下超过保存天数的年月日文件夹
    void deleteOldFolders(const QString& basePath, int daysToKeep = 7);//删掉一星期以前的文件夹

    QString mainWorkDir = QStringLiteral("");
    QString pointDirName = QStringLiteral("pointCloud");
    void CalculateStatistics();//计算CPK值
    struct
    {
        double meanWidth;
        double meanDepth;
        double standardDeviationDepth;//标准差
        double standardDeviationWidth;//标准差
        double cp_Depth_up;     
        double cp_Depth_down;//// 过程能力指数;
        double cp_Width_up;
        double cp_Width_down;//// 过程能力指数;
        double Cpk_Width;
        double Cpk_Depth;

    }SelectedData;//计算cpk值
     
 private Q_SLOTS :
     void  onReceiveStatus(QString);
     void  onslotReceiveCloud();
     void onBtnParamSaveClicked();
     void onBtnParamReadClicked();
     void onbtnSavePointClicked();
     void onbtnOutPutDirectory_ResultClicked();
     void onbtnOutPutDirectoryClicked();
     void onbtnDisConnectPLCClicked();
     void onbtnConnectPLCClicked();
     void onbtnDisConnectCamera_BClicked();
     void onbtnConnectCamera_BClicked();
     void onbtnDisConnectCameraClicked();
     void onbtnConnectCameraClicked();
     void onbtnStopCollectPointClicked();     
     void onbtnStartCollectPointClicked();
     void onbtnStopCollectPointClicked_B();     
     void onbtnStartCollectPointClicked_B();
 private Q_SLOTS :
        void on_btnConnectCamera_clicked();//连接轮廓仪A
        void on_btnDisConnectCamera_clicked();//断开轮廓仪A
        void on_btnConnectCamera_B_clicked();//连接轮廓仪B
        void on_btnDisConnectCamera_B_clicked();//断开轮廓仪B
        void on_btnStartCollectPoint_A_clicked();//开始采集A
        void on_btnStartCollectPoint_clicked();//总体开始采集
        void on_btnStopCollectPoint_A_clicked();//停止采集A
        void on_btnStartCollectPoint_B_clicked();//开始采集B
        void on_btnStopCollectPoint_B_clicked();//停止采集B
        void on_btnOutPutDirectory_clicked();//浏览
        void on_btnOutPutDirectory_Result_clicked();//浏览
        void on_btnSignIn_clicked();//登录
        void on_btnCameraA_clicked();//处理 
        void on_btnCameraB_clicked();//处理 
        void on_btnClearRecord_clicked();//清理日志
        //浏览导出表格的路径包含A B
        void on_btnBrowse_A_clicked();//浏览A
        void on_btnBrowse_B_clicked();//浏览B
        void on_btnInput_B_clicked();//导出B
        void on_btnInput_A_clicked();//导出A        
        void on_btnSavePoint_clicked();//导出A        
public:
    void on_btnSavePoint_clickedS();//开始采集

#pragma region 点云识别  PYF 写目前不用了
public:
    struct RecognizeResult {
        std::vector<double> width;
        std::vector<double> depth;
        double minWidth; double minDepth;
        double maxWidth; double maxDepth;
        double meanWidth; double meanDepth;
    }InfoResult;
    pcl::PointCloud<pcl::PointXYZ>::Ptr slidingAverageZ(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, int half_w);
    pcl::PointCloud<pcl::PointXYZ>::Ptr medianFilterZ(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, int half_w);
      int  Single_Recognition(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud);
      void  Multify_Recognition(std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> cloud);
      int  InfoResult_Calculate();
      double calculateDistance(const pcl::PointXYZRGB& pt_left, const pcl::PointXYZRGB& pt_right);
      void  updateViewer(
          pcl::PointCloud<pcl::PointXYZ>::Ptr show_source_cloud = nullptr,
          pcl::PointCloud<pcl::PointXYZRGB>::Ptr show_up_Points_left = nullptr,
          pcl::PointCloud<pcl::PointXYZRGB>::Ptr show_up_Points_right = nullptr,
             pcl::PointCloud<pcl::PointXYZRGB>::Ptr show_down_Points=nullptr,
          bool frontView = false);
      void  updateTable();//更新表格显示
      void  new_A_updateTable();//更新表格显示
      bool  Reco_Protection(pcl::PointXYZRGB pt_left, pcl::PointXYZRGB pt_right, pcl::PointXYZRGB pt_down);
#pragma endregion


#pragma region 点云显示
public:
    pcl::ModelCoefficients::Ptr coefficients; // 单帧的平面模型
    pcl::PointCloud<pcl::PointXYZ>::Ptr source_cloud;
    pcl::PointCloud<pcl::PointXYZ>::Ptr source_cloud_raw; // 未裁剪的原始点云A（每次识别都从这里重新裁剪）
    pcl::PointCloud<pcl::PointXYZ>::Ptr source_cloud_Roi;
    pcl::PointCloud<pcl::PointXYZ>::Ptr source_cloud_Roi_B;
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> separate_clouds; // 分离后的点云集
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> source_separate_clouds; // 分离后的点云集
    std::vector<int> ID;  // 用来存储识别帧的索引
    std::vector<int> ID_NEW;  // 用来存储识别帧的索引
   
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr up_Points_left;      // 左上特征点集
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr up_Points_right;     // 右上特征点集
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr down_Points;         // 底部特征点集
    void  roi_Setting(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud);
    void  showPointCloud(pcl::PointCloud<pcl::PointXYZ>& input);
    void  initUIViewer();
    bool actionViewer = false;
    vtkSmartPointer<vtkRenderer> GlobalMyViewRendererXia;
    vtkSmartPointer<vtkRenderWindow> GlobalMyViewRenderWindowXia;
    void  pointsClear();//清空点云
private Q_SLOTS:
    void on_btnLoadCloud_clicked();//导入点云
    void on_btnRecoCloud_clicked();//识别点云
    void on_btndebug_A_clicked();//debug
    void on_btnSetting_clicked();//设置
    void on_btnCommunication_clicked();//通信窗口
#pragma endregion
private Q_SLOTS:
    void  slotTableSelectionChanged();//表格显示和事件响应
    void  new_slotTableSelectionChanged();//表格显示和事件响应
    void  new_B_slotTableSelectionChanged();//表格显示和事件响应
    void  TableFrame_Action(int idx_max);
    void  TableFrame_Action_B(int idx_max);
private:
    void  showSingleFrame3D(int idx_max);//在3D视图显示单帧点云和帧号
    void  showSingleFrame3D_B(int idx_max);//在3D视图显示单帧点云和帧号（B相机）
    void  scrollTableToFrame(int idx_max);//播放时把表格A滚动到对应帧所在行
    void  scrollTableToFrame_B(int idx_max);//播放时把表格B滚动到对应帧所在行
    QTimer* tablePlayTimer = nullptr;//A相机逐帧播放定时器
    QTimer* tablePlayTimer_B = nullptr;//B相机逐帧播放定时器
    int tablePlayIndex = 0;//当前播放到的帧位置
    int tablePlayIndex_B = 0;//当前播放到的帧位置
#pragma region 点云处理
    public:
        struct sandian_suoyin
        {
            std::vector<double> left_index;
            std::vector<double> right_index;
            std::vector<double> down_index;
        }sandian_suoyin;

        struct Calucate_Width_Depth
        {
          std::vector<double> m_width;
          std::vector<double> m_depth;
          double m_max_width;
          double m_min_width;
          double m_mean_width;
          
          double m_max_depth;
          double m_min_depth;
          double m_mean_depth;
        }Calucate_Width_Depth;

        struct ThreePoint2RGBcloud
        {
            pcl::PointCloud<pcl::PointXYZRGB>::Ptr RGB_left_Cloud;
            pcl::PointCloud<pcl::PointXYZRGB>::Ptr RGB_right_Cloud;
            pcl::PointCloud<pcl::PointXYZRGB>::Ptr RGB_down_Cloud;
        };
        struct ThreePoint
        {
             pcl::PointXYZ  leftShoulder;
             pcl::PointXYZ  rightShoulder;
             pcl::PointXYZ  downShoulder;
        };
       pcl::PointCloud<pcl::PointXYZ>::Ptr roiAcquire(pcl::PointCloud<pcl::PointXYZ>::Ptr  sourcecloud, double roiPercent, double centerPercent);
       std::vector< pcl::PointCloud<pcl::PointXYZ>::Ptr> NineJie(pcl::PointCloud<pcl::PointXYZ>::Ptr  roiCloud);
       ThreePoint YIJie(  pcl::PointCloud<pcl::PointXYZ>::Ptr  yijieCloud, int pinghuaxishu);
       PolePieceMeasureWin::ThreePoint singleRecongize(std::vector< pcl::PointCloud<pcl::PointXYZ>::Ptr>  threeJieCloud, int pinghuaxishu); 
       bool multifyRecognize(std::vector< pcl::PointCloud<pcl::PointXYZ>::Ptr>  multifyCloud,int pinghuaxishu=10);
       ThreePoint2RGBcloud  ThreePointToRGBcloud(std::vector<ThreePoint> _vectorThreePoint);
       void ShowThreeVectorPoint(ThreePoint2RGBcloud _ThreePoint2RGBcloud);
       std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> separateCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr sourcedCloud);
       bool StartRecongize(pcl::PointCloud<pcl::PointXYZ>::Ptr source_Cloud);
       void Init_Clear();
       void Result_A_Show();//结果显示
       PolePieceMeasureWin::ThreePoint2RGBcloud _ThreePoint2RGBcloud;
       std::vector<PolePieceMeasureWin::ThreePoint> _multifyRecognize;
       std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> _separateCloud;
       //直线拟合近似主方向 RANSC方法
       pcl::PointCloud<pcl::PointXYZ>::Ptr nihe_Roate(pcl::PointCloud<pcl::PointXYZ>::Ptr inputCloud);
       double calTransform(double length, double angle);
       pcl::PointCloud<pcl::PointXYZ>::Ptr roi_cloud;// (new pcl::PointCloud<pcl::PointXYZ>);
       pcl::PointCloud<pcl::PointXYZ>::Ptr roi_cloud_Roi;// (new pcl::PointCloud<pcl::PointXYZ>);
       pcl::PointCloud<pcl::PointXYZ>::Ptr roi_cloud_Roi_B;// (new pcl::PointCloud<pcl::PointXYZ>);
       double roiPercent = 0.0;
       double centerPercent = 0.0;// 中心位置百分比 centerPercent
#pragma endregion


#pragma region PLC
 public:

public:
     void on_btnDisConnectPLC_clicked();//PLC 断开
     void on_btnConnectPLC_clicked();//PLC 连接
     void on_btnWritePLCReister_clicked();//写入值
     void on_btnReadPLCReister_clicked();//读取值
     void on_btnBatchWritePlc_clicked();//批量写入值
     void on_btnBatchReadPlc_clicked();//批量读取值
     void slotReceiveOuMoRon(QVector<quint16> val);
private Q_SLOTS:
     void onPlcSignalsUpdated();//每轮 PLC 信号读取完成后调用
     void plcWriteCamResult(int cameraIndex, float startValue, float resultValue);//相机结果回写PLC 
     void receiveCommunicateMessage(const QString& msg);
#pragma endregion

#pragma region Socket客户端通信
 public:
     static const int SOCKET_RECONNECT_INTERVAL = 5000;//自动重连间隔(ms)
     QTcpSocket* socketClient = nullptr;//socket客户端对象
     QTimer* socketReconnectTimer = nullptr;//socket自动重连定时器
     bool socketAutoReconnect = true;//是否允许自动重连（手动断开时置false）
     QString socketLastIp;//最近一次连接的服务器IP
     quint16 socketLastPort = 0;//最近一次连接的服务器端口
     bool connectSocketServer(const QString& ip, quint16 port, int timeoutMs = 3000);//连接socket服务器
     bool writeSocketServerData(const QByteArray& data);//给socket服务器写入数据
     void startSocketReconnect();//启动自动重连
 private Q_SLOTS:
     void onSocketReadyRead();//接收socket服务器消息
     void onSocketConnected();//socket连接服务器成功
     void onSocketDisconnected();//socket与服务器断开连接
     void onSocketError(QAbstractSocket::SocketError error);//socket错误
     void onSocketReconnectTimeout();//socket自动重连
#pragma endregion
#pragma region HMI通信显示和连接
 public:
     void on_btnConnectServer_clicked();//连接HMI
     void on_btnDisConnectServer_clicked();//断开HMI
     void on_btnSendMessage_clicked();;//断开HMI

#pragma endregion
#pragma region 数据图形化显示
 public:
       void Show_CurrentAB_Table_Show();
       void Show_CurrentAB_Table_Show_Empty_B();
       void Show_CurrentAB_Table_Show_Empty_A();
       void tableAB_Show();
       void setHeaderText(QGraphicsTextItem* m_headerText, const QStringList& lines);//左上角显示平均值，标准差和Cpk
       std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> showResultPoint;
       std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> showResultPoint_B;
       std::vector<PolePieceMeasureWin::ThreePoint>    show3Points;
       QValueAxis * m_axisX = nullptr;
       QValueAxis * m_axisY = nullptr;
 private Q_SLOTS:
     void on_btnLoadPointsToExcel_clicked();//读取值
     void on_btnTestShow_clicked();//测试 
   
#pragma endregion



#pragma region 折线图形化显示
 public:
     void show_A_Depth_Line_Chart(QVector<QPointF> data1, QVector<QPointF> data2, QVector<QPointF> depth_min, QVector<QPointF> depth_max);//show_A_Depth_Line_Chart
     void show_A_Width_Line_Chart(QVector<QPointF> data1, QVector<QPointF> data2, QVector<QPointF> width_min, QVector<QPointF> width_max);//show_A_Width_Line_Chart
     void show_B_Depth_Line_Chart(QVector<QPointF> data1, QVector<QPointF> data2, QVector<QPointF> depth_min, QVector<QPointF> depth_max);//show_B_Depth_Line_Chart
     void show_B_Width_Line_Chart(QVector<QPointF> data1, QVector<QPointF> data2, QVector<QPointF> width_min, QVector<QPointF> width_max);//show_B_Width_Line_Chart
      QVector<QPointF> cloudToXZ(const pcl::PointCloud<pcl::PointXYZ>& cloud,double scaleValue=1);//将点云转换成QVector<QPointF>类型，便于图表显示

 private Q_SLOTS:
      void on_btnLength_A_Picture_clicked();
      void on_btnShort_A_Picture_clicked();
#pragma endregion
private:
    void startCameraTask(bool isCameraA, bool isConnect, bool showErrorDialog = true);//在子线程中连接/断开相机
    void finishCameraTask(bool isCameraA, bool isConnect, bool success, const QString& errorMessage, bool showErrorDialog = true);//回到UI线程更新状态
    bool ensureCameraConnected(bool isCameraA);//未连接时自动连接相机（失败不弹窗）
    bool cameraTaskRunningA = false;
    bool cameraTaskRunningB = false;
    QVector<QThread*> cameraTaskThreads;

    Ui::PolePieceMeasureWinClass *ui;
    Ui::CommunicateClass*  CommunicateUi = nullptr;
    Ui::SubWindowClass* ParamUi = nullptr; 
    Ui::DataExcelClass* DataExcelUi = nullptr;//表格ui
    Ui::LogIn* LoginUi = nullptr;
    QDialog* CommunicateDialog = nullptr;
    QDialog* ParametersDialog = nullptr;
    QDialog* LoginDialog = nullptr;
    QDialog* excelDialog = nullptr;//表格
    ZoomChartView* m_chartView_A_Depth = nullptr;   // 用来放图
    ZoomChartView* m_chartView_A_Width = nullptr;   // 用来放图
    ZoomChartView* m_chartView_B_Depth = nullptr;   // 用来放图
    ZoomChartView* m_chartView_B_Width = nullptr;   // 用来放图
    pcl::visualization::PCLVisualizer::Ptr viewer;//定义显示
    pcl::visualization::PCLVisualizer::Ptr viewer_B;//定义显示



//d登录
    public:
        //登录
       // void onOpenLoginWindow();
        QString currentPassword;
        QString hashPassword(const QString& password);
        void onLogin();
        void onLogout();


//参数信息 相机的参数信息和PLC的参数信息
#pragma region 参数设置 
 public:
      struct {
         QString Camra_A_IP;//相机IP
         QString Camra_B_IP;//相机IP
         QString PointOutPath;  //点云输出路径
         QString PointOutPath_B;  //点云B输出路径
         QString PointOutPath_Json;  //点云B输出路径
         QString CameraConnectState_A;  //相机连接状态
         QString CameraConnectState_B;  //相机连接状态
     }InfoCamera;
     struct {
         QString PLC_IP;//PLC IP地址
         QString PLC_PORT;//PLC 端口号 
         QString PLCConnectState;  //PLC连接状态 
     }InfoPLC; 
     Communication::PlcSignals m_plcSignals;   // 最近一次 PLC->CCD 信号快照
     struct {
         QString HMI_IP;//HMI IP地址
         QString HMI_PORT;//HMI 端口号 
         QString HMIConnectState;  //HMI连接状态 
     }InfoHMI; 
     struct {
         QString editSinglePointsPiture;//斜线点云帧数
         QString editPointStartFramNumSlade;//斜线点云帧数
         QString editCycleLineAngle;//划线角度
		 QString editLineSpaceDistance;//划线行间距(mm)
         QString editCheck_Spot_Num;//点检帧数：
         QString editRoiPercent;//ROI相对宽度(%)：
         QString editCentrePoint_A;//ROI焦点位置(%)：
         QString editCentrePoint_B;//ROI焦点位置(%)：
         QString editPingHuaXiShu;//点云平滑系数
         QString editGaoDuChaThreshold;//高度差阈值(mm)
         QString editCloudShowDis;//点云间距(mm)

         QString editDetectedDepthMin;//深度阈值Min(um)
         QString editDetectedDepthMax;//深度阈值Max(um)
         QString editDetectedWidthMin;//宽度阈值Min(um)
         QString editDetectedWidthMax;//宽度阈值Max(um)

         QString editMaxWidth;//最小宽度阈值(mm)：
         QString editRANSAC;//距离阈值(mm)：
         QString editAngle;//识别角度(°)：
         QString editEdge;//底点位置阈值(%)：
         QString editCheckThreshold;//底点位置阈值(%)：
         QString editRadius;//左肩点斜率控制：
         QString editTorlance;//右肩点斜率控制：
         
         QString edit_Depth_A_Coefficient;//A面槽深系数
         QString edit_Width_A_Coefficient;//A面槽宽系数
         QString edit_Depth_B_Coefficient;//B面槽深系数
         QString edit_Width_B_Coefficient;//B面槽宽系数 
     }InfoSuanFa;
     struct {
         QString excel_A_OutPath;  //excel导出输出路径
         QString excel_B_OutPath;  //excel导出输出路径

     }InfoExcel;
     void iniSettingParam();//加载设置参数
     void initIniSettingParam();//加载设置参数
     void destroySettingParam();//保存设置参数
	 void paramCommunicate();//通信参数设置
#pragma endregion

     //B面检测头函数和全局变量
#pragma region 点云处理 
     public:
         bool RightMostIndex_B = false;//最右边点
         bool LeftMostIndex_B = false;//最左边点 
         pcl::PointCloud<pcl::PointXYZ>::Ptr slidingAverageZ_B(
             const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, int half_w);
         pcl::ModelCoefficients::Ptr coefficients_B; // 单帧的平面模型
         pcl::PointCloud<pcl::PointXYZ>::Ptr source_cloud_B;//B面处理的原始点云
         pcl::PointCloud<pcl::PointXYZ>::Ptr source_cloud_raw_B; // 未裁剪的原始点云B（每次识别都从这里重新裁剪）
         std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> separate_clouds_B; // 原始ROI分离后的点云集
         std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> source_separate_clouds_B; // 原始ROI分离后的点云集
          ThreePoint YIJie_B(pcl::PointCloud<pcl::PointXYZ>::Ptr  yijieCloud, int pinghuaxishu);//单独处理三节分成一节的情况
         PolePieceMeasureWin::ThreePoint singleRecongize_B(std::vector< pcl::PointCloud<pcl::PointXYZ>::Ptr>  threeJieCloud, int pinghuaxishu);//逐帧处理
         bool multifyRecognize_B(std::vector< pcl::PointCloud<pcl::PointXYZ>::Ptr>  multifyCloud, int pinghuaxishu = 10);//多帧处理
         bool StartRecongize_B(pcl::PointCloud<pcl::PointXYZ>::Ptr source_Cloud);//开始识别
         void Init_Clear_B();
         std::vector<PolePieceMeasureWin::ThreePoint> _multifyRecognize_B;
         std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> _separateCloud_B;
         pcl::PointCloud<pcl::PointXYZ>::Ptr roi_cloud_B;// (new pcl::PointCloud<pcl::PointXYZ>);
         double roiPercent_B = 0.0;
         double centerPercent_B = 0.0;

private Q_SLOTS:
    void  onReceiveStatus_B(QString);
    void  onslotReceiveCloud_B();
    //void on_btnStartCollectPoint_B_clicked();//开始采集
    //void on_btnStopCollectPoint_B_clicked();//停止采集
#pragma endregion

#pragma region 点云处理结果
     public:
         struct RecognizeResult_B {
             std::vector<double> width;
             std::vector<double> depth;
             double minWidth; double minDepth;
             double maxWidth; double maxDepth;
             double meanWidth; double meanDepth;
         }InfoResult_B;
         struct sandian_suoyin_B
         {
             std::vector<double> left_index;
             std::vector<double> right_index;
             std::vector<double> down_index;
         }sandian_suoyin_B;

         struct Calucate_Width_Depth_B
         {
             std::vector<double> m_width;
             std::vector<double> m_depth;
             double m_max_width;
             double m_min_width;
             double m_mean_width;

             double m_max_depth;
             double m_min_depth;
             double m_mean_depth;
         }Calucate_Width_Depth_B;
private Q_SLOTS:
#pragma endregion

#pragma region 点云显示
     public:
         std::vector<int> ID_NEW_B;  // 用来存储识别帧的索引
         struct ThreePoint2RGBcloud_B
         {
             pcl::PointCloud<pcl::PointXYZRGB>::Ptr RGB_left_Cloud;
             pcl::PointCloud<pcl::PointXYZRGB>::Ptr RGB_right_Cloud;
             pcl::PointCloud<pcl::PointXYZRGB>::Ptr RGB_down_Cloud;
         }ThreePoint2RGBcloud_B;
         struct ThreePoint_B
         {
             pcl::PointXYZ  leftShoulder;
             pcl::PointXYZ  rightShoulder;
             pcl::PointXYZ  downShoulder;
         }ThreePoint_B;
         ThreePoint2RGBcloud  ThreePointToRGBcloud_B(std::vector<ThreePoint> _vectorThreePoint);
         void ShowThreeVectorPoint_B(ThreePoint2RGBcloud _ThreePoint2RGBcloud);

         PolePieceMeasureWin::ThreePoint2RGBcloud _ThreePoint2RGBcloud_B;

private Q_SLOTS:
#pragma endregion

#pragma region 控件结果显示
     public:

private Q_SLOTS:
#pragma endregion

#pragma region 图表显示
     public:
         std::vector<int> ID_SELECT_B;//显示索引
         int num_measure_B = 0;//显示OK NG数量
         //显示折线图上面的点
         QVector<QPointF> depth_data1_B;
         QVector<QPointF> depth_data1_B_min;
         QVector<QPointF> depth_data1_B_max;
         QVector<QPointF> cpk_depth_data1_B;
         QVector<QPointF> width_data1_B;
         QVector<QPointF> width_data1_B_min;
         QVector<QPointF> width_data1_B_max;
         QVector<QPointF> cpk_width_data1_B;
         //显示单帧折线图时的肩点和底部点
         QVector<QPointF> customPts_B;
         QVector<QPointF> customPts_bottom_B;
         struct
         {
             double meanWidth;
             double meanDepth;
             double standardDeviationDepth;//标准差
             double standardDeviationWidth;//标准差
             double cp_Depth_up;
             double cp_Depth_down;//// 过程能力指数;
             double cp_Width_up;
             double cp_Width_down;//// 过程能力指数;
             double Cpk_Width;
             double Cpk_Depth;

         }SelectedData_B;//计算cpk值
         void  updateViewer_B(
             pcl::PointCloud<pcl::PointXYZ>::Ptr show_source_cloud = nullptr,
             pcl::PointCloud<pcl::PointXYZRGB>::Ptr show_up_Points_left = nullptr,
             pcl::PointCloud<pcl::PointXYZRGB>::Ptr show_up_Points_right = nullptr,
             pcl::PointCloud<pcl::PointXYZRGB>::Ptr show_down_Points = nullptr,
             bool frontView = false);
         void new_B_updateTable();//更新表格显示
         void Result_B_Show();//结果显示
         void Show_CurrentAB_Table_Show_B();

private Q_SLOTS:
#pragma endregion
/*取图前发送POSITION*/
#pragma region 点检功能执行
     public:
		 bool dianjian_A = false;//点检A
		 bool dianjian_B = false;//点检B

          pcl::PointCloud<pcl::PointXYZ>::Ptr m_Spot_Check_Cloud_A = nullptr;//点检点云
          pcl::PointCloud<pcl::PointXYZ>::Ptr m_Spot_Check_Cloud_B = nullptr;//点检点云B
          pcl::PointCloud<pcl::PointXYZRGB>::Ptr m_Spot_Check_Shoulder_Point_A = nullptr;//点检识别肩点点云
          //点检最低点   先将点云排序然后取最低的前十位索引的点Z值求平均 得到最低Z值   
          //点检高点     先以最低点的索引为基准，向前取二十点和向后取二十点，求
          //点检块 宽度：50、80、120微米  深度：30、40、50微米
          //需要将点检的点云取出来，
		 pcl::PointCloud<pcl::PointXYZ>::Ptr Seperate_Spot_Check_Cloud_A( pcl::PointCloud<pcl::PointXYZ>::Ptr sr_cloud,int index);//点检分离后的点云
          pcl::PointCloud<pcl::PointXYZ>::Ptr  mergeRange(const std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>& sep_cloud,
              int min_index, int max_index);

          //点检单个槽的计算结果：宽度/深度字段与普通检测的Calucate_Width_Depth一致
          struct SpotCheck_SlotResult
          {
              bool valid = false;
              bool ok = false;
              QString recipeName;
              std::vector<double> m_width;
              std::vector<double> m_depth;
              double m_max_width = 0.0;
              double m_min_width = 0.0;
              double m_mean_width = 0.0;
              double m_max_depth = 0.0;
              double m_min_depth = 0.0;
              double m_mean_depth = 0.0;
              double minWidthLimit = 0.0;
              double maxWidthLimit = 0.0;
              double minDepthLimit = 0.0;
              double maxDepthLimit = 0.0;
              double cloudShowDis = 0.003;
              int singlePointsPicture = 0;
              std::vector<int> frameIds;
              std::vector<int> displayFrameIds;
              std::vector<PolePieceMeasureWin::ThreePoint> threePoints;
              std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> frameClouds;
              pcl::PointCloud<pcl::PointXYZ>::Ptr slotCloud;
              pcl::PointCloud<pcl::PointXYZRGB>::Ptr shoulderLeft;
              pcl::PointCloud<pcl::PointXYZRGB>::Ptr shoulderRight;
              pcl::PointCloud<pcl::PointXYZRGB>::Ptr shoulderDown;
          };
          std::vector<SpotCheck_SlotResult> m_SpotCheck_Result_A;//点检A三个槽的结果
          std::vector<SpotCheck_SlotResult> m_SpotCheck_Result_B;//点检B三个槽的结果
          //点检：ROI后按x方向三等份
          std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> SpotCheck_DivideThree(pcl::PointCloud<pcl::PointXYZ>::Ptr roiCloud);
          //点检：计算单个槽的肩点、宽度和深度
          bool SpotCheck_ComputeSlot_A(pcl::PointCloud<pcl::PointXYZ>::Ptr slotCloud, int slotIndex, SpotCheck_SlotResult& slotResult);
          bool SpotCheck_ComputeSlot_B(pcl::PointCloud<pcl::PointXYZ>::Ptr slotCloud, int slotIndex, SpotCheck_SlotResult& slotResult);
          //点检：裁剪ROI->三等份->分帧->按配方顺序计算
          void SpotCheck_Recongize_A();
          void SpotCheck_Recongize_B();
          //点检：显示指定槽的肩点点云和结果
          void SpotCheck_Show_A(int slotIndex);
          void SpotCheck_Show_B(int slotIndex);
          void SpotCheck_ShowSelected(int slotIndex);
          //点检：点击结果表格时显示选中行的单帧点云和肩点
          void SpotCheck_ShowFrame_A(int slotIndex, int dataIndex);
          void SpotCheck_ShowFrame_B(int slotIndex, int dataIndex);
          void SpotCheck_ShowFrames_A(int slotIndex, const std::vector<int>& dataIndices);
          void SpotCheck_ShowFrames_B(int slotIndex, const std::vector<int>& dataIndices);
          void SpotCheck_ShowFrame2D_A(int slotIndex, int dataIndex);
          void SpotCheck_ShowFrame2D_B(int slotIndex, int dataIndex);
          void SpotCheck_UpdateMultiSummary_A(const SpotCheck_SlotResult& slotResult, const std::vector<int>& dataIndices);
          void SpotCheck_UpdateMultiSummary_B(const SpotCheck_SlotResult& slotResult, const std::vector<int>& dataIndices);
          void SpotCheck_TableSelectionChanged_A();
          void SpotCheck_TableSelectionChanged_B();
          int m_SpotCheck_CurrentSlot_A = -1;
          int m_SpotCheck_CurrentSlot_B = -1;
          bool m_SpotCheck_TableActive_A = false;
          bool m_SpotCheck_TableActive_B = false;
          void SpotCheck_UpdateResultTable_A(const SpotCheck_SlotResult& slotResult);
          void SpotCheck_UpdateResultTable_B(const SpotCheck_SlotResult& slotResult);
          void SpotCheck_UpdateSummary_A(const SpotCheck_SlotResult& slotResult);
          void SpotCheck_UpdateSummary_B(const SpotCheck_SlotResult& slotResult);
          void SpotCheck_UpdateFrameSummary_A(const SpotCheck_SlotResult& slotResult, int dataIndex);
          void SpotCheck_UpdateFrameSummary_B(const SpotCheck_SlotResult& slotResult, int dataIndex);
          //点检：A/B面三个槽的结果汇总到“点检结果显示”表格
          void SpotCheck_UpdateOverviewTable();
private Q_SLOTS:
           void on_btnCheck_Spot_A_clicked();		  
           void on_btnCheck_Spot_B_clicked();		  
           void on_btnCheck_Spot_Recongize_A_clicked();
           void on_btnCheck_Spot_Recongize_B_clicked();
           void on_comboBoxSpotCheckShow_currentIndexChanged(int index);
           void updateLineSpacePercent();
            pcl::PointCloud<pcl::PointXYZ>::Ptr slash_line_deal_A(pcl::PointCloud<pcl::PointXYZ>::Ptr src_cloud , double roi_Percent,double center_Percent);//划线
           pcl::PointCloud<pcl::PointXYZ>::Ptr slash_line_deal_B(pcl::PointCloud<pcl::PointXYZ>::Ptr src_cloud , double roi_Percent,double center_Percent);//划线

#pragma endregion
#pragma region   work 线程
     public:
         Work* m_workThread = nullptr;
		 Work* m_workThread_B = nullptr;
         void startWork();
#pragma endregion

#pragma region   配方读写
     public:

         QMap<QString, QString> recipeFileMap;// 方案列表: json文件名 → 文件完整路径
         QString currentLoadedRecipeFile;    // 当前所加载配方名称 (json文件名，包括后缀)
         // 把editJsonPath目录下所有Json文件加载到配方下拉框
         void refreshRecipeCombo();
         // 根据文件名导入配方Json，显示到UI
         bool loadRecipeByName(const QString& recipeName);
         // 把当前执行的配方Json文件复制到指定结果目录
         QString saveCurrentRecipeToDir(const QString& targetDir);
		 private Q_SLOTS:
			 void on_btnOutPutDirectory_Json_clicked();//选择配方路径
			 void on_btnAddRecipe_clicked();//新增配方
			 void on_btnSaveRecipe_clicked();//保存配方
			 void on_btnDeleteRecipe_clicked();//删除配方
			 void on_comboBoxCurrentJson_currentIndexChanged(int index);//切换配方时加载参数
#pragma endregion





 };

