#include "PolePieceMeasureWin.h"

#include <QAbstractSocket>
#include <QHostAddress>
#include <QMutex>
#include <QMutexLocker>
#include <exception>

namespace
{
enum CameraConnectStep
{
    CameraStepNone = 0,
    CameraStepConstructSdk,
    CameraStepConstructSystem,
    CameraStepParseIp,
    CameraStepAddSensor,
    CameraStepConnectSensor,
    CameraStepEnableData,
    CameraStepSdkException,
};

QMutex& goSdkAssemblyMutex()
{
    static QMutex mutex;
    return mutex;
}

kStatus constructGoSdkAssembly(kAssembly* api)
{
    QMutexLocker locker(&goSdkAssemblyMutex());
    return GoSdk_Construct(api);
}

void destroyGoSdkAssembly(kAssembly* api)
{
    if (api == kNULL || *api == kNULL)
    {
        return;
    }

    QMutexLocker locker(&goSdkAssemblyMutex());
    GoDestroy(*api);
    *api = kNULL;
}

struct CameraConnectAttempt
{
    CameraConnectStep step = CameraStepNone;
    int status = kOK;
};

bool isSensorConnectedRaw(GoSensor sensor)
{
    __try
    {
        return GoSensor_IsConnected(sensor) == kTRUE;
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        return false;
    }
}

void destroyCameraObjectsRaw(kAssembly* api, GoSystem* system, GoSensor* sensor)
{
    __try
    {
        if (*sensor != kNULL)
        {
            GoSensor_Disconnect(*sensor);
            GoDestroy(*sensor);
            *sensor = kNULL;
        }
        if (*system != kNULL)
        {
            GoDestroy(*system);
            *system = kNULL;
        }
        destroyGoSdkAssembly(api);
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        *sensor = kNULL;
        *system = kNULL;
        *api = kNULL;
    }
}

bool connectCameraSdkRaw(kAssembly* api, GoSystem* system, GoSensor* sensor,
                         const char* ipAddressText, CameraConnectAttempt* attempt)
{
    attempt->step = CameraStepNone;
    attempt->status = kOK;

    __try
    {
        if (*sensor != kNULL && GoSensor_IsConnected(*sensor))
        {
            return true;
        }

        destroyCameraObjectsRaw(api, system, sensor);

        attempt->step = CameraStepConstructSdk;
        if ((attempt->status = constructGoSdkAssembly(api)) != kOK)
        {
            return false;
        }

        //不使用自动发现，避免两个 GoSystem 的后台发现线程互相干扰
        attempt->step = CameraStepConstructSystem;
        if ((attempt->status = GoSystem_ConstructEx(system, kNULL)) != kOK)
        {
            return false;
        }

        attempt->step = CameraStepParseIp;
        kIpAddress ipAddress;
        if ((attempt->status = kIpAddress_Parse(&ipAddress, ipAddressText)) != kOK)
        {
            return false;
        }

        //按 IP 直接创建相机对象，每个相机独立连接，不依赖公共发现列表
        attempt->step = CameraStepAddSensor;
        GoAddressInfo addressInfo = {};
        addressInfo.useDhcp = kFALSE;
        addressInfo.address = ipAddress;
        GoPortInfo portInfo = {};
        portInfo.controlPort = GO_CONTROL_PORT_CONTROL;
        portInfo.upgradePort = GO_CONTROL_PORT_UPGRADE;
        portInfo.webPort = GO_SDK_RESERVED_PORT_DEFAULT_SENSOR_HTTP_SERVER;
        portInfo.dataPort = GO_SENSOR_DATA_PORT;
        portInfo.healthPort = GO_SENSOR_HEALTH_PORT;
        *sensor = kNULL;
        attempt->status = GoSystem_AddSensor(*system, &addressInfo, &portInfo, sensor);
        if (attempt->status != kOK || *sensor == kNULL)
        {
            *sensor = kNULL;
            if (attempt->status == kOK)
            {
                attempt->status = kERROR;
            }
            return false;
        }

        attempt->step = CameraStepConnectSensor;
        if ((attempt->status = GoSensor_Connect(*sensor)) != kOK)
        {
            return false;
        }

        attempt->step = CameraStepEnableData;
        if ((attempt->status = GoSensor_EnableData(*sensor, kTRUE)) != kOK)
        {
            return false;
        }

        attempt->step = CameraStepNone;
        return true;
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        attempt->step = CameraStepSdkException;
        attempt->status = kERROR;
        return false;
    }
}

bool disconnectCameraSdkRaw(kAssembly* api, GoSystem* system, GoSensor* sensor, int* status)
{
    *status = kOK;

    __try
    {
        if (*sensor != kNULL)
        {
            GoSensor_Stop(*sensor);
            GoSensor_EnableData(*sensor, kFALSE);
            *status = GoSensor_Disconnect(*sensor);
            GoDestroy(*sensor);
            *sensor = kNULL;
        }

        if (*system != kNULL)
        {
            GoDestroy(*system);
            *system = kNULL;
        }

        destroyGoSdkAssembly(api);

        return *status == kOK;
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        *sensor = kNULL;
        *system = kNULL;
        *api = kNULL;
        *status = kERROR;
        return false;
    }
}

template <typename CameraType>
bool connectCameraBlocking(CameraType* camera, const QString& sensorIp, QString& errorMessage)
{
    if (camera == nullptr)
    {
        errorMessage = QStringLiteral("相机对象未初始化");
        return false;
    }

    const QString ipAddress = sensorIp.trimmed();
    if (ipAddress.isEmpty())
    {
        errorMessage = QStringLiteral("相机IP不能为空");
        return false;
    }

    QHostAddress address;
    if (!address.setAddress(ipAddress)
        || address.protocol() != QAbstractSocket::IPv4Protocol)
    {
        errorMessage = QStringLiteral("相机IP格式错误");
        return false;
    }

    if (camera->CameraConnectFlag == kOK
        && camera->sensor != kNULL
        && isSensorConnectedRaw(camera->sensor))
    {
        return true;
    }

    const QByteArray ipAddressBytes = ipAddress.toLatin1();
    CameraConnectAttempt attempt;
    bool success = false;

    try
    {
        success = connectCameraSdkRaw(&camera->api, &camera->system, &camera->sensor,
                                      ipAddressBytes.constData(), &attempt);
    }
    catch (const std::exception& exception)
    {
        attempt.step = CameraStepSdkException;
        attempt.status = kERROR;
        errorMessage = QStringLiteral("相机SDK抛出异常：") + QString::fromLocal8Bit(exception.what());
    }
    catch (...)
    {
        attempt.step = CameraStepSdkException;
        attempt.status = kERROR;
        errorMessage = QStringLiteral("相机SDK抛出未知异常");
    }

    if (success)
    {
        camera->CameraConnectFlag = kOK;
        return true;
    }

    camera->CameraConnectFlag = kOK - 1;
    destroyCameraObjectsRaw(&camera->api, &camera->system, &camera->sensor);

    if (errorMessage.isEmpty())
    {
        switch (attempt.step)
        {
        case CameraStepConstructSdk:
            errorMessage = QStringLiteral("初始化Gocator SDK失败");
            break;
        case CameraStepConstructSystem:
            errorMessage = QStringLiteral("创建Gocator系统对象失败");
            break;
        case CameraStepParseIp:
            errorMessage = QStringLiteral("相机IP格式错误");
            break;
        case CameraStepAddSensor:
            errorMessage = QStringLiteral("相机地址配置失败");
            break;
        case CameraStepConnectSensor:
            errorMessage = QStringLiteral("相机连接失败");
            break;
        case CameraStepEnableData:
            errorMessage = QStringLiteral("启用相机数据通道失败");
            break;
        case CameraStepSdkException:
            errorMessage = QStringLiteral("相机SDK调用异常（请检查SDK与运行库版本）");
            break;
        default:
            errorMessage = QStringLiteral("相机连接失败");
            break;
        }
    }

    if (attempt.status != kOK && attempt.status != kERROR)
    {
        errorMessage += QStringLiteral("，错误码：%1").arg(attempt.status);
    }

    return false;
}

template <typename CameraType>
bool disconnectCameraBlocking(CameraType* camera, QString& errorMessage)
{
    if (camera == nullptr)
    {
        errorMessage = QStringLiteral("相机对象未初始化");
        return false;
    }

    if (camera->ThreadStatus != CameraType::SYS_NOWORK)
    {
        errorMessage = QStringLiteral("相机正在工作，请先停止采集再断开连接");
        return false;
    }

    if (camera->sensor == kNULL && camera->system == kNULL && camera->api == kNULL)
    {
        camera->CameraConnectFlag = kOK - 1;
        return true;
    }

    int status = kOK;
    bool success = false;

    try
    {
        success = disconnectCameraSdkRaw(&camera->api, &camera->system, &camera->sensor, &status);
    }
    catch (...)
    {
        status = kERROR;
        success = false;
    }

    camera->CameraConnectFlag = kOK - 1;

    if (!success)
    {
        if (status == kERROR)
        {
            errorMessage = QStringLiteral("相机断开连接时SDK调用异常（请检查SDK与运行库版本）");
        }
        else
        {
            errorMessage = QStringLiteral("相机断开连接失败，错误码：%1").arg(status);
        }
    }

    return success;
}
}

void  PolePieceMeasureWin::InitScanTab()
{
    QSettings ini(iniPath, QSettings::IniFormat);
    if (plc == nullptr)
        plc = new Communication();

    if (_callOneTimes == nullptr)
        _callOneTimes = new CallOneTimes();
    _callOneTimes->start();
    _callOneTimes->ThreadStatus = CallOneTimes::SYS_NOWORK;
    if (_callOneTimes_B == nullptr)
        _callOneTimes_B = new CallOneTimes_B();
    _callOneTimes_B->start();
    _callOneTimes_B->ThreadStatus = CallOneTimes::SYS_NOWORK;
    connect(_callOneTimes, SIGNAL(onsendStatus(QString)), this, SLOT(onReceiveStatus(QString)));
    connect(_callOneTimes_B, SIGNAL(onsendStatus(QString)), this, SLOT(onReceiveStatus_B(QString)));
    connect(_callOneTimes, &CallOneTimes::onsendCloudDeal, this, &PolePieceMeasureWin::onslotReceiveCloud, Qt::UniqueConnection);
    connect(_callOneTimes_B, &CallOneTimes_B::onsendCloudDeal_B, this, &PolePieceMeasureWin::onslotReceiveCloud_B, Qt::UniqueConnection);
    connect(plc, &Communication::sendCommunicateMessage, this, &PolePieceMeasureWin::receiveCommunicateMessage, Qt::UniqueConnection);
    connect(plc, &Communication::plcSignalsUpdated, this, &PolePieceMeasureWin::onPlcSignalsUpdated, Qt::UniqueConnection);
    ui->tabWidget_LineChart->removeTab(2);
}
void PolePieceMeasureWin::DestroyScanTab()
{
    QSettings ini(iniPath, QSettings::IniFormat);
    //ini.setValue(QStringLiteral("scan/editOutPath"), ui->editOutPath->text());

}

void PolePieceMeasureWin::startCameraTask(bool isCameraA, bool isConnect, bool showErrorDialog)
{
    bool& taskRunning = isCameraA ? cameraTaskRunningA : cameraTaskRunningB;
    if (taskRunning)
    {
        return;
    }
    taskRunning = true;

    if (ParamUi != nullptr)
    {
        if (isCameraA)
        {
            ParamUi->btnConnectCamera->setEnabled(false);
            ParamUi->btnDisConnectCamera->setEnabled(false);
            if (isConnect)
            {
                ParamUi->CameraConnectState->setText(QStringLiteral("connecting..."));
            }
        }
        else
        {
            ParamUi->btnConnectCamera_B->setEnabled(false);
            ParamUi->btnDisConnectCamera_B->setEnabled(false);
            if (isConnect)
            {
                ParamUi->CameraConnectState_B->setText(QStringLiteral("connecting..."));
            }
        }
    }

    const QString cameraName = isCameraA ? QStringLiteral("A") : QStringLiteral("B");
    RecordData(cameraName + (isConnect ? QStringLiteral("相机连接中...") : QStringLiteral("相机断开中...")));

    const QString sensorIp = isCameraA ? InfoCamera.Camra_A_IP : InfoCamera.Camra_B_IP;
    CallOneTimes* cameraA = _callOneTimes;
    CallOneTimes_B* cameraB = _callOneTimes_B;

    QThread* taskThread = QThread::create([this, isCameraA, isConnect, sensorIp, cameraA, cameraB, showErrorDialog]() {
        QString errorMessage;
        bool success = false;

        try
        {
            if (isCameraA)
            {
                if (cameraA == nullptr)
                {
                    errorMessage = QStringLiteral("相机对象未初始化");
                }
                else if (isConnect)
                {
                    success = connectCameraBlocking(cameraA, sensorIp, errorMessage);
                }
                else
                {
                    success = disconnectCameraBlocking(cameraA, errorMessage);
                }
            }
            else
            {
                if (cameraB == nullptr)
                {
                    errorMessage = QStringLiteral("相机对象未初始化");
                }
                else if (isConnect)
                {
                    success = connectCameraBlocking(cameraB, sensorIp, errorMessage);
                }
                else
                {
                    success = disconnectCameraBlocking(cameraB, errorMessage);
                }
            }
        }
        catch (const std::exception& exception)
        {
            success = false;
            errorMessage = QStringLiteral("相机操作异常：") + QString::fromLocal8Bit(exception.what());
        }
        catch (...)
        {
            success = false;
            errorMessage = QStringLiteral("相机操作发生未知异常");
        }

        QMetaObject::invokeMethod(this, [this, isCameraA, isConnect, success, errorMessage, showErrorDialog]() {
            finishCameraTask(isCameraA, isConnect, success, errorMessage, showErrorDialog);
        }, Qt::QueuedConnection);
    });

    if (taskThread == nullptr)
    {
        taskRunning = false;
        finishCameraTask(isCameraA, isConnect, false, QStringLiteral("无法创建相机操作线程"), showErrorDialog);
        return;
    }

    cameraTaskThreads.append(taskThread);
    connect(taskThread, &QThread::finished, this, [this, taskThread]() {
        cameraTaskThreads.removeOne(taskThread);
        taskThread->deleteLater();
    });
    taskThread->start();
}

void PolePieceMeasureWin::finishCameraTask(bool isCameraA, bool isConnect, bool success, const QString& errorMessage, bool showErrorDialog)
{
    if (m_isClosing.load(std::memory_order_relaxed))
    {
        return;
    }
    if (isCameraA)
    {
        cameraTaskRunningA = false;
    }
    else
    {
        cameraTaskRunningB = false;
    }

    const QString cameraName = isCameraA ? QStringLiteral("A") : QStringLiteral("B");
    QLabel* stateLabel = nullptr;
    QPushButton* btnConnect = nullptr;
    QPushButton* btnDisconnect = nullptr;
    hgHMI_labelLED* cameraLed = isCameraA ? labelledCAM_A : labelledCAM_B;

    if (ParamUi != nullptr)
    {
        stateLabel = isCameraA ? ParamUi->CameraConnectState : ParamUi->CameraConnectState_B;
        btnConnect = isCameraA ? ParamUi->btnConnectCamera : ParamUi->btnConnectCamera_B;
        btnDisconnect = isCameraA ? ParamUi->btnDisConnectCamera : ParamUi->btnDisConnectCamera_B;
        if (btnConnect != nullptr)
        {
            btnConnect->setEnabled(true);
        }
        if (btnDisconnect != nullptr)
        {
            btnDisconnect->setEnabled(true);
        }
    }

    if (success)
    {
        const QString state = isConnect ? QStringLiteral("connected") : QStringLiteral("unconnected");
        if (stateLabel != nullptr)
        {
            stateLabel->setText(state);
        }
        if (isCameraA)
        {
            InfoCamera.CameraConnectState_A = state;
        }
        else
        {
            InfoCamera.CameraConnectState_B = state;
        }
        if (cameraLed != nullptr)
        {
            cameraLed->setLedOn(isConnect);
        }
        RecordData(cameraName + (isConnect ? QStringLiteral("相机连接成功") : QStringLiteral("相机断开成功")));
        return;
    }

    if (isConnect)
    {
        const QString state = QStringLiteral("unconnected");
        if (stateLabel != nullptr)
        {
            stateLabel->setText(state);
        }
        if (isCameraA)
        {
            InfoCamera.CameraConnectState_A = state;
        }
        else
        {
            InfoCamera.CameraConnectState_B = state;
        }
        if (cameraLed != nullptr)
        {
            cameraLed->setLedOn(false);
        }
        RecordData(cameraName + QStringLiteral("相机连接失败：") + errorMessage, 2);
        if (showErrorDialog)
        {
            QMessageBox::warning(this, QStringLiteral("Tips"), cameraName + QStringLiteral("相机连接失败\n") + errorMessage);
        }
    }
    else
    {
        RecordData(cameraName + QStringLiteral("相机断开连接失败：") + errorMessage, 2);
        if (showErrorDialog)
        {
            QMessageBox::warning(this, QStringLiteral("Tips"), cameraName + QStringLiteral("相机断开连接失败\n") + errorMessage);
        }
    }
}

bool PolePieceMeasureWin::ensureCameraConnected(bool isCameraA)
{
    if (ParamUi == nullptr)
    {
        return false;
    }

    QLabel* stateLabel = isCameraA ? ParamUi->CameraConnectState : ParamUi->CameraConnectState_B;
    if (stateLabel != nullptr && stateLabel->text() == QStringLiteral("connected"))
    {
        return true;
    }

    bool& taskRunning = isCameraA ? cameraTaskRunningA : cameraTaskRunningB;
    if (taskRunning)
    {
        return false;
    }
    taskRunning = true;

    QPushButton* btnConnect = isCameraA ? ParamUi->btnConnectCamera : ParamUi->btnConnectCamera_B;
    QPushButton* btnDisconnect = isCameraA ? ParamUi->btnDisConnectCamera : ParamUi->btnDisConnectCamera_B;
    if (btnConnect != nullptr)
    {
        btnConnect->setEnabled(false);
    }
    if (btnDisconnect != nullptr)
    {
        btnDisconnect->setEnabled(false);
    }
    if (stateLabel != nullptr)
    {
        stateLabel->setText(QStringLiteral("connecting..."));
    }

    const QString cameraName = isCameraA ? QStringLiteral("A") : QStringLiteral("B");
    RecordData(cameraName + QStringLiteral("相机未连接，自动连接中..."));
    const QString sensorIp = isCameraA ? InfoCamera.Camra_A_IP : InfoCamera.Camra_B_IP;
    QString errorMessage;
    bool success = false;
    try
    {
        if (isCameraA)
        {
            success = _callOneTimes != nullptr && connectCameraBlocking(_callOneTimes, sensorIp, errorMessage);
        }
        else
        {
            success = _callOneTimes_B != nullptr && connectCameraBlocking(_callOneTimes_B, sensorIp, errorMessage);
        }
    }
    catch (const std::exception& exception)
    {
        success = false;
        errorMessage = QStringLiteral("相机操作异常：") + QString::fromLocal8Bit(exception.what());
    }
    catch (...)
    {
        success = false;
        errorMessage = QStringLiteral("相机操作发生未知异常");
    }

    finishCameraTask(isCameraA, true, success, errorMessage, false);
    return success;
}

void PolePieceMeasureWin::on_btnBrowse_A_clicked()//浏览A
{
    QString  folderPath = QFileDialog::getExistingDirectory(this, tr("Select Folder"),
        "", QFileDialog::ShowDirsOnly
        | QFileDialog::DontUseNativeDialog);
    if (!folderPath.isNull()) {
        DataExcelUi->editPath_A->setText(folderPath);
       // _callOneTimes->SavePath = folderPath;
        InfoExcel.excel_A_OutPath = folderPath;

    }
    else {
        //点的是取消
        return;
    }

}
void PolePieceMeasureWin::on_btnBrowse_B_clicked()//浏览B
{
    QString  folderPath = QFileDialog::getExistingDirectory(this, tr("Select Folder"),
        "", QFileDialog::ShowDirsOnly
        | QFileDialog::DontUseNativeDialog);
    if (!folderPath.isNull()) {
        DataExcelUi->editPath_B->setText(folderPath);
        // _callOneTimes->SavePath = folderPath;
        InfoExcel.excel_B_OutPath = folderPath;

    }
    else {
        //点的是取消
        return;
    }
}
void PolePieceMeasureWin::on_btnInput_A_clicked()//导出A  
{
    QString fileName = DataExcelUi->editPath_A->text() + QStringLiteral("/A.csv");
    /*QString fileName = QFileDialog::getSaveFileName(this,
        tr("保存CSV文件"),
        "export.csv",
        tr("CSV Files (*.csv)"));*/

    if (fileName.isEmpty()) return;

    QFile file(fileName);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        QMessageBox::critical(this, QStringLiteral("错误"), QStringLiteral("无法创建文件"));
        return;
    }

    QTextStream stream(&file);
    stream.setCodec("UTF-8");
    stream.setGenerateByteOrderMark(true); // Excel需要BOM来识别UTF-8

    // 写入表头
    QStringList headers;
    for (int col = 0; col < DataExcelUi->tableWidgetExcel_A->columnCount(); ++col) {
        QTableWidgetItem* header = DataExcelUi->tableWidgetExcel_A->horizontalHeaderItem(col);
        headers << (header ? header->text() : QString("Column %1").arg(col + 1));
    }
    stream << headers.join(",") << "\n";

    // 写入数据（处理逗号和引号）
    for (int row = 0; row < DataExcelUi->tableWidgetExcel_A->rowCount(); ++row) {
        QStringList rowData;
        for (int col = 0; col < DataExcelUi->tableWidgetExcel_A->columnCount(); ++col) {
            QTableWidgetItem* item = DataExcelUi->tableWidgetExcel_A->item(row, col);
            QString text = item ? item->text() : "";

            // 如果包含逗号或引号，需要转义
            if (text.contains(",") || text.contains("\"") || text.contains("\n")) {
                text.replace("\"", "\"\""); // 双引号转义
                text = QString("\"%1\"").arg(text);
            }
            rowData << text;
        }
        stream << rowData.join(",") << "\n";
    }

    file.close();
    QMessageBox::information(this, QStringLiteral("成功"), QStringLiteral("导出A面数据成功！可用Excel打开"));
}
void PolePieceMeasureWin::on_btnInput_B_clicked()//导出B
{
    QString fileName = DataExcelUi->editPath_B->text() + QStringLiteral("/B.csv"); 
    if (fileName.isEmpty()) return;

    QFile file(fileName);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        QMessageBox::critical(this, QStringLiteral("错误"), QStringLiteral("无法创建文件"));
        return;
    }

    QTextStream stream(&file);
    stream.setCodec("UTF-8");
    stream.setGenerateByteOrderMark(true); // Excel需要BOM来识别UTF-8

    // 写入表头
    QStringList headers;
    for (int col = 0; col < DataExcelUi->tableWidgetExcel_B->columnCount(); ++col) {
        QTableWidgetItem* header = DataExcelUi->tableWidgetExcel_B->horizontalHeaderItem(col);
        headers << (header ? header->text() : QString("Column %1").arg(col + 1));
    }
    stream << headers.join(",") << "\n";

    // 写入数据（处理逗号和引号）
    for (int row = 0; row < DataExcelUi->tableWidgetExcel_B->rowCount(); ++row) {
        QStringList rowData;
        for (int col = 0; col < DataExcelUi->tableWidgetExcel_B->columnCount(); ++col) {
            QTableWidgetItem* item = DataExcelUi->tableWidgetExcel_B->item(row, col);
            QString text = item ? item->text() : "";

            // 如果包含逗号或引号，需要转义
            if (text.contains(",") || text.contains("\"") || text.contains("\n")) {
                text.replace("\"", "\"\""); // 双引号转义
                text = QString("\"%1\"").arg(text);
            }
            rowData << text;
        }
        stream << rowData.join(",") << "\n";
    }

    file.close();
    QMessageBox::information(this, QStringLiteral("成功"), QStringLiteral("导出B面数据成功！可用Excel打开"));
}

void PolePieceMeasureWin::on_btnOutPutDirectory_Result_clicked()//
{
    QString  folderPath = QFileDialog::getExistingDirectory(this, tr("Select Folder"),
        "", QFileDialog::ShowDirsOnly
        | QFileDialog::DontUseNativeDialog);
    if (!folderPath.isNull()) {
        ParamUi->editOutPath_Result->setText(folderPath);
        _callOneTimes_B->SavePath = folderPath;
        InfoCamera.PointOutPath_B = folderPath;

    }
    else {
        //点的是取消
        return;
    }
}
void PolePieceMeasureWin::on_btnOutPutDirectory_clicked()//
{
    QString  folderPath = QFileDialog::getExistingDirectory(this, tr("Select Folder"),
        "", QFileDialog::ShowDirsOnly
        | QFileDialog::DontUseNativeDialog);
    if (!folderPath.isNull()) {
         ParamUi->editOutPath->setText(folderPath);
         _callOneTimes->SavePath = folderPath;
         InfoCamera.PointOutPath = folderPath;
         
    }
    else {
        //点的是取消
        return;
    }
    
}
 
void  PolePieceMeasureWin::onReceiveStatus(QString content)
{
    if (m_isClosing.load(std::memory_order_relaxed))
    {
        return;
    }
    if (content.contains(QStringLiteral("A相机开始采集成功")))
    {
        //需要给PLC发送开始检测完成信号void Communication::setCamera1Command(float startValue, float resultValue)
		plc->setCamera1Command(10, 0);
        qInfo() << QStringLiteral("写入PLC开始采集反馈A10");
    }
    else if (content.contains(QStringLiteral("A相机开始采集失败")))
    {
        plc->setCamera1Command(11, 0); 
        qInfo() << QStringLiteral("写入PLC开始采集反馈A11");

    }
    RecordData((QStringLiteral("A:")+content),1);

}
void PolePieceMeasureWin::on_btnStartCollectPoint_clicked()//A相机开始采集
{

}
void PolePieceMeasureWin::on_btnStartCollectPoint_A_clicked()//A相机开始采集
{ 
    if (ParamUi->CameraConnectState->text() != QStringLiteral("connected"))
    {
        QMessageBox::warning(this, QStringLiteral("Tips"), QStringLiteral("A相机未连接"));
        return;
    }
    /*if (ParamUi->CameraConnectState_B->text() != QStringLiteral("connected"))
    {
        QMessageBox::warning(this, QStringLiteral("Tips"), QStringLiteral("B相机未连接"));
        return;
    }*/
    _callOneTimes->ThreadStatus = CallOneTimes::SYS_CAMERA_START_COLLECT;
    //_callOneTimes_B->ThreadStatus = CallOneTimes_B::SYS_CAMERA_START_COLLECT;
     _callOneTimes->_callOneTimesMainWork = ParamUi->editOutPath->text();
    //_callOneTimes_B->_callOneTimesMainWork = ParamUi->editOutPath_Result->text();
}

void PolePieceMeasureWin::on_btnStopCollectPoint_A_clicked()//A相机停止采集
{  
    if (ParamUi->CameraConnectState->text() != QStringLiteral("connected"))
    {
        QMessageBox::warning(this, QStringLiteral("Tips"), QStringLiteral("A相机未连接"));
        return;
    }

    /* if (ParamUi->CameraConnectState_B->text() != QStringLiteral("connected"))
     {
         QMessageBox::warning(this, QStringLiteral("Tips"), QStringLiteral("B相机未连接"));
         return;
     }*/
    _callOneTimes->ThreadStatus = CallOneTimes::SYS_CAMERA_STOP_COLLECT;
    //_callOneTimes_B->ThreadStatus = CallOneTimes_B::SYS_CAMERA_STOP_COLLECT;

}


void PolePieceMeasureWin::on_btnStartCollectPoint_B_clicked()//B相机开始采集
{
     
    if (ParamUi->CameraConnectState_B->text() != QStringLiteral("connected"))
    {
        QMessageBox::warning(this, QStringLiteral("Tips"), QStringLiteral("B相机未连接"));
        return;
    }
     _callOneTimes_B->ThreadStatus = CallOneTimes_B::SYS_CAMERA_START_COLLECT;
     _callOneTimes_B->_callOneTimesMainWork = ParamUi->editOutPath_Result->text();
}
void PolePieceMeasureWin::on_btnStopCollectPoint_B_clicked()//B相机停止采集
{   
     if (ParamUi->CameraConnectState_B->text() != QStringLiteral("connected"))
     {
         QMessageBox::warning(this, QStringLiteral("Tips"), QStringLiteral("B相机未连接"));
         return;
     }
     _callOneTimes_B->ThreadStatus = CallOneTimes_B::SYS_CAMERA_STOP_COLLECT;
}
void PolePieceMeasureWin::CreateWorkDir(QString mainDir)
{
    QDateTime date = QDateTime::currentDateTime();
    //QString strWorkName = QStringLiteral("CL2407221123");//test
    QString strWorkName = QStringLiteral("HG") + date.toString("yyMMddHHmm");
    mainWorkDir = mainDir + QStringLiteral("/") + strWorkName;
    QString pointDir = mainWorkDir + QStringLiteral("/") + pointDirName;
    QDir dir;//创建空目录，如果已存在，则删除后创建
    if (!dir.exists(mainWorkDir)) {
        dir.mkpath(mainWorkDir);
    }
    else {
        if (!dir.exists(mainWorkDir))
            dir.mkpath(mainWorkDir);
    }
    dir.mkpath(pointDir);
    _callOneTimes->SavePath = pointDir;
}
QString PolePieceMeasureWin::CreateOkNgTimeDir(const QString& mainPath,bool isOK)
{
    QDir dir;
    if (!dir.exists(mainPath)) {
        dir.mkpath(mainPath);//主文件夹不存在则创建
    }
    QDateTime now = QDateTime::currentDateTime();
    QString dateDir = mainPath + QStringLiteral("/") + now.toString(QStringLiteral("yyyy-MM-dd"));//大文件夹：年月日
    if (!dir.exists(dateDir)) {
        dir.mkpath(dateDir);//大文件夹不存在则创建
    }
    QString timeName = now.toString(QStringLiteral("HHmmss"));//小文件夹：当前时刻
    QString fullPath;
    if(isOK)
    {
        fullPath = dateDir + QStringLiteral("/OK/") + timeName;
        dir.mkpath(fullPath);
    }
    else
    {
        fullPath = dateDir + QStringLiteral("/NG/") + timeName;
        dir.mkpath(fullPath);
    }
    return fullPath;
}
void PolePieceMeasureWin::deleteOldDateDir(const QString& mainPath, int daysToKeep)
{
    QDir dir(mainPath);
    if (!dir.exists()) return;

    // 设置过滤器：只匹配 yyyy-MM-dd 的年月日文件夹
    dir.setNameFilters(QStringList() << "[0-9][0-9][0-9][0-9]-[0-9][0-9]-[0-9][0-9]");
    dir.setFilter(QDir::Dirs | QDir::NoDotAndDotDot);

    QDate cutoffDate = QDate::currentDate().addDays(-daysToKeep);//保存天数范围外的截止日期
    QRegularExpression re("^(\\d{4})-(\\d{2})-(\\d{2})$");

    foreach(QString folderName, dir.entryList()) {
        QRegularExpressionMatch match = re.match(folderName);
        if (!match.hasMatch()) continue;

        // 解析文件夹名中的年月日
        QDate folderDate(match.captured(1).toInt(), match.captured(2).toInt(), match.captured(3).toInt());
        if (!folderDate.isValid()) continue;

        if (folderDate < cutoffDate) {
            QDir oldDir(dir.absoluteFilePath(folderName));
            oldDir.removeRecursively();//删除超过保存天数的文件夹
        }
    }
}
void PolePieceMeasureWin::deleteOldFolders(const QString& basePath, int daysToKeep)
{
    QDir dir(basePath);
    if (!dir.exists()) return;

    // 设置过滤器：只匹配 SKY + 10位数字 的文件夹
    dir.setNameFilters(QStringList() << "SKY[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]");
    dir.setFilter(QDir::Dirs | QDir::NoDotAndDotDot);

    QDateTime now = QDateTime::currentDateTime();
    QDateTime cutoffDate = now.addDays(-daysToKeep);

    // 正则解析：SKY(yy)(MM)(dd)(HH)(mm)
    QRegularExpression re("^SKY(\\d{2})(\\d{2})(\\d{2})(\\d{2})(\\d{2})$");

    foreach(QString folderName, dir.entryList()) {
        QRegularExpressionMatch match = re.match(folderName);
        if (!match.hasMatch()) continue;

        // 提取各组成部分
        int year = match.captured(1).toInt();
        int month = match.captured(2).toInt();
        int day = match.captured(3).toInt();
        int hour = match.captured(4).toInt();
        int minute = match.captured(5).toInt();

        // 处理年份：25 -> 2025（假设50以下为2000+）
        year = (year < 50) ? (2000 + year) : (1900 + year);

        // 构建日期对象
        QDateTime folderDate(QDate(year, month, day), QTime(hour, minute));
        if (!folderDate.isValid()) {
            // qDebug() << "无效日期格式:" << folderName;
            continue;
        }

        // 判断是否超过10天
        if (folderDate < cutoffDate) {
            QString fullPath = dir.absoluteFilePath(folderName);
            QDir oldDir(fullPath);

            if (oldDir.removeRecursively()) {
                // qDebug() << "已删除:" << folderName
                   //  << "(创建于:" << folderDate.toString("yyyy-MM-dd hh:mm") << ")";
               // updateRecord(QStringLiteral("已删除旧文件夹::%1(创建于%2)").arg(folderName).arg(folderDate.toString("yyyy-MM-dd hh:mm")));

            }
            else {
                //qDebug() << "删除失败:" << folderName;
               // updateRecord(QStringLiteral("❌ 删除失败:%1").arg(folderName));
            }
        }
    }
}

void PolePieceMeasureWin::on_btnCameraB_clicked()//处理
{
    // on_btnConnectCamera_clicked();
    const int playIntervalMs = 100;

    // 再次点击时停止播放
    if (tablePlayTimer_B != nullptr && tablePlayTimer_B->isActive())
    {
        tablePlayTimer_B->stop();
        tablePlayIndex_B = 0;
        return;
    }

    if (ID_NEW_B.empty() || ID_SELECT_B.empty() || _multifyRecognize_B.empty() || source_separate_clouds_B.empty())
    {
        QMessageBox::warning(this, QStringLiteral("Tips"), QStringLiteral("没有可播放的点云帧"));
        return;
    }

    const int frameCount = static_cast<int>(std::min(ID_NEW_B.size(), ID_SELECT_B.size()));

    // 播放前准备单帧点云集（与点击表格时的3D显示保持一致，只重建一次）
    if (ui->checkbox_roi->isChecked() && roi_cloud_B && !roi_cloud_B->empty())
        separate_clouds_B = separateCloud(roi_cloud_B);
    else if (source_cloud_B && !source_cloud_B->empty())
        separate_clouds_B = separateCloud(source_cloud_B);

    if (tablePlayTimer_B == nullptr)
    {
        tablePlayTimer_B = new QTimer(this);
        connect(tablePlayTimer_B, &QTimer::timeout, this, [this]() {
            const int frameCount = static_cast<int>(std::min(ID_NEW_B.size(), ID_SELECT_B.size()));
            if (tablePlayIndex_B >= frameCount)
            {
                tablePlayTimer_B->stop();
                tablePlayIndex_B = 0;
                return;
            }

            TableFrame_Action_B(tablePlayIndex_B);
            showSingleFrame3D_B(tablePlayIndex_B);
            scrollTableToFrame_B(tablePlayIndex_B);
            ++tablePlayIndex_B;

            if (tablePlayIndex_B >= frameCount)
            {
                tablePlayTimer_B->stop();
                tablePlayIndex_B = 0;
            }
            });
    }

    // 从第一帧开始播放，之后由定时器逐帧切换
    tablePlayIndex_B = 0;
    TableFrame_Action_B(tablePlayIndex_B);
    showSingleFrame3D_B(tablePlayIndex_B);
    scrollTableToFrame_B(tablePlayIndex_B);
    ++tablePlayIndex_B;

    if (tablePlayIndex_B < frameCount)
    {
        tablePlayTimer_B->start(playIntervalMs);
    }
}
 
 
void PolePieceMeasureWin::scrollTableToFrame(int frameIndex)
{
    if (frameIndex < 0 || frameIndex >= static_cast<int>(ID_NEW.size()))
        return;

    const int frameId = ID_NEW[frameIndex];
    for (int row = 0; row < ui->tableFrame->rowCount(); ++row)
    {
        QTableWidgetItem* idItem = ui->tableFrame->item(row, 0);
        if (idItem && idItem->text().toInt() == frameId)
        {
            ui->tableFrame->scrollToItem(idItem, QAbstractItemView::PositionAtCenter);
            break;
        }
    }
}

void PolePieceMeasureWin::scrollTableToFrame_B(int frameIndex)
{
    if (frameIndex < 0 || frameIndex >= static_cast<int>(ID_NEW_B.size()))
        return;

    const int frameId = ID_NEW_B[frameIndex];
    for (int row = 0; row < ui->tableFrame_B->rowCount(); ++row)
    {
        QTableWidgetItem* idItem = ui->tableFrame_B->item(row, 0);
        if (idItem && idItem->text().toInt() == frameId)
        {
            ui->tableFrame_B->scrollToItem(idItem, QAbstractItemView::PositionAtCenter);
            break;
        }
    }
}

void PolePieceMeasureWin::on_btnCameraA_clicked()//处理
{
    // on_btnConnectCamera_clicked();
    const int playIntervalMs = 50;

    // 再次点击时停止播放
    if (tablePlayTimer != nullptr && tablePlayTimer->isActive())
    {
        tablePlayTimer->stop();
        tablePlayIndex = 0;
        return;
    }

    if (ID_NEW.empty() || ID_SELECT.empty() || _multifyRecognize.empty() || source_separate_clouds.empty())
    {
        QMessageBox::warning(this, QStringLiteral("Tips"), QStringLiteral("没有可播放的点云帧"));
        return;
    }

    const int frameCount = static_cast<int>(std::min(ID_NEW.size(), ID_SELECT.size()));

    // 播放前准备单帧点云集（与点击表格时的3D显示保持一致，只重建一次）
    if (ui->checkbox_roi->isChecked() && roi_cloud && !roi_cloud->empty())
        separate_clouds = separateCloud(roi_cloud);
    else if (source_cloud && !source_cloud->empty())
        separate_clouds = separateCloud(source_cloud);

    if (tablePlayTimer == nullptr)
    {
        tablePlayTimer = new QTimer(this);
        connect(tablePlayTimer, &QTimer::timeout, this, [this]() {
            const int frameCount = static_cast<int>(std::min(ID_NEW.size(), ID_SELECT.size()));
            if (tablePlayIndex >= frameCount)
            {
                tablePlayTimer->stop();
                tablePlayIndex = 0;
                return;
            }

            TableFrame_Action(tablePlayIndex);
            showSingleFrame3D(tablePlayIndex);
            scrollTableToFrame(tablePlayIndex);
            ++tablePlayIndex;

            if (tablePlayIndex >= frameCount)
            {
                tablePlayTimer->stop();
                tablePlayIndex = 0;
            }
            });
    }

    // 从第一帧开始播放，之后由定时器逐帧切换
    tablePlayIndex = 0;
    TableFrame_Action(tablePlayIndex);
    showSingleFrame3D(tablePlayIndex);
    scrollTableToFrame(tablePlayIndex);
    ++tablePlayIndex;

    if (tablePlayIndex < frameCount)
    {
        tablePlayTimer->start(playIntervalMs);
    }
}
 
void PolePieceMeasureWin::on_btnSavePoint_clicked()//先暂时换成信息导入的情况
{
   //A、B相机各自独立连接，互不等待
   iniSettingParam();
   startCameraTask(true, true, false);
   startCameraTask(false, true, false);
   on_btnConnectServer_clicked();
   onbtnConnectPLCClicked();


}
void PolePieceMeasureWin::on_btnSavePoint_clickedS()//先暂时换成信息导入的情况
{
   
    //使用堆分配对话框和 UI，避免栈对象生命周期问题
    //excelDialog = new QDialog(this);//#include "ui_DataExcel.h" 
    //DataExcelUi = new Ui::DataExcelClass();
    //DataExcelUi->setupUi(excelDialog);
    if (excelDialog == nullptr)
    {
        return;
    }
    //基础配置：非模态显示，窗口打开时不影响主界面其他控件使用
    excelDialog->setWindowTitle("excel");
    excelDialog->setModal(false);
   
    connect(DataExcelUi->btnInput_A, &QPushButton::clicked, this,&PolePieceMeasureWin::on_btnInput_A_clicked, Qt::UniqueConnection);//导入A
    connect(DataExcelUi->btnBrowse_A, &QPushButton::clicked, this, &PolePieceMeasureWin::on_btnBrowse_A_clicked, Qt::UniqueConnection);//浏览A

    connect(DataExcelUi->btnInput_B, &QPushButton::clicked, this, &PolePieceMeasureWin::on_btnInput_B_clicked, Qt::UniqueConnection);//导入B

    connect(DataExcelUi->btnBrowse_B, &QPushButton::clicked, this, &PolePieceMeasureWin::on_btnBrowse_B_clicked, Qt::UniqueConnection);

    //最小化或最大化后再次点击按钮时恢复正常显示
    if (excelDialog->isMinimized() || excelDialog->isMaximized())
    {
        excelDialog->showNormal();
    }
    else
    {
        excelDialog->show();
    }
    excelDialog->raise();
    excelDialog->activateWindow();
}
void PolePieceMeasureWin::on_btnConnectCamera_B_clicked()//连接轮廓仪B
{
    startCameraTask(false, true);
    return;

    GoDataSet dataset = kNULL;

    if (GoSystem_ReceiveData(_callOneTimes_B->system, &dataset, RECEIVE_TIMEOUT) == kOK)
    {
        CallOneTimes_B::ProfilePoint** surfaceBuffer = NULL;
        k32u surfaceBufferHeight = 0;

        printf("Dataset count: %u\n", (k32u)GoDataSet_Count(dataset));
        for (size_t i = 0; i < GoDataSet_Count(dataset); ++i)
        {
            GoDataMsg dataObj = GoDataSet_At(dataset, i);
            switch (GoDataMsg_Type(dataObj))
            {
            case GO_DATA_MESSAGE_TYPE_STAMP:
            {
                GoStampMsg stampMsg = dataObj;
                printf("  Stamp Message batch count: %u\n\n", (k32u)GoStampMsg_Count(stampMsg));

                for (int j = 0; j < GoStampMsg_Count(stampMsg); j++)
                {
                    GoStamp* stamp = GoStampMsg_At(stampMsg, j);
                    printf("  Timestamp: %llu\n", stamp->timestamp);
                    printf("  Encoder position at leading edge: %lld\n", stamp->encoder);
                    printf("  Frame index: %llu\n", stamp->frameIndex);
                }
            }
            break;
            case GO_DATA_MESSAGE_TYPE_UNIFORM_SURFACE:
            {
                GoSurfaceMsg surfaceMsg = dataObj;
                unsigned int rowIdx, colIdx;

                double XResolution = NM_TO_MM(GoSurfaceMsg_XResolution(surfaceMsg));
                double YResolution = NM_TO_MM(GoSurfaceMsg_YResolution(surfaceMsg));
                double ZResolution = NM_TO_MM(GoSurfaceMsg_ZResolution(surfaceMsg));
                double XOffset = UM_TO_MM(GoSurfaceMsg_XOffset(surfaceMsg));
                double YOffset = UM_TO_MM(GoSurfaceMsg_YOffset(surfaceMsg));
                double ZOffset = UM_TO_MM(GoSurfaceMsg_ZOffset(surfaceMsg));

                printf("  Surface data width: %lu\n", (k32u)GoSurfaceMsg_Width(surfaceMsg));
                printf("  Surface data length: %lu\n", (k32u)GoSurfaceMsg_Length(surfaceMsg));

                //allocate memory if needed
                if (surfaceBuffer == NULL)
                {
                    surfaceBuffer = static_cast<CallOneTimes_B::ProfilePoint**>(malloc(GoSurfaceMsg_Length(surfaceMsg) * sizeof(CallOneTimes_B::ProfilePoint*)));

                    for (size_t j = 0; j < GoSurfaceMsg_Length(surfaceMsg); j++)
                    {
                        surfaceBuffer[j] = static_cast<CallOneTimes_B::ProfilePoint*>(malloc(GoSurfaceMsg_Width(surfaceMsg) * sizeof(CallOneTimes_B::ProfilePoint)));
                    }

                    surfaceBufferHeight = (k32u)GoSurfaceMsg_Length(surfaceMsg);
                }
                pcl::PointCloud<pcl::PointXYZ>::Ptr collectCloudPoint(new pcl::PointCloud<pcl::PointXYZ>);

                for (rowIdx = 0; rowIdx < GoSurfaceMsg_Length(surfaceMsg); rowIdx++)
                {
                    k16s* data = GoSurfaceMsg_RowAt(surfaceMsg, rowIdx);

                    for (colIdx = 0; colIdx < GoSurfaceMsg_Width(surfaceMsg); colIdx++)
                    {
                        // gocator transmits range data as 16-bit signed integers
                        // to translate 16-bit range data to engineering units, the calculation for each point is: 
                        //          X: XOffset + columnIndex * XResolution 
                        //          Y: YOffset + rowIndex * YResolution
                        //          Z: ZOffset + height_map[rowIndex][columnIndex] * ZResolution

                        surfaceBuffer[rowIdx][colIdx].x = XOffset + XResolution * colIdx;
                        surfaceBuffer[rowIdx][colIdx].y = YOffset + YResolution * rowIdx;


                        if (data[colIdx] != INVALID_RANGE_16BIT)
                        {
                            surfaceBuffer[rowIdx][colIdx].z = ZOffset + ZResolution * data[colIdx];
                        }
                        else
                        {
                            surfaceBuffer[rowIdx][colIdx].z = INVALID_RANGE_DOUBLE;
                        }
                        pcl::PointXYZ point;
                        point.x = static_cast<float>(colIdx * XResolution);
                        point.y = static_cast<float>(rowIdx * YResolution);
                        point.z = static_cast<float>(surfaceBuffer[rowIdx][colIdx].z);
                        collectCloudPoint->push_back(point);
                    }
                }
                pcl::PointCloud<pcl::PointXYZ>::Ptr clouds(new pcl::PointCloud<pcl::PointXYZ>);
                clouds = collectCloudPoint;
                pcl::PCLPointCloud2 cloud2;
                // pcl::toPCLPointCloud2(*cloud, cloud2);
                pcl::toPCLPointCloud2(*clouds, cloud2);
                QString filePath = "D:/project/PolePieceMeasure/PolePieceMeasureWin/x64/Release/ply/20251118.ply";
                int ret = pcl::io::savePLYFileBinary(filePath.toStdString(), *clouds);
                // int result = pcl::io::savePLYFile("D:/project/PolePieceMeasure/PolePieceMeasureWin/x64/Release/ply/20251118.ply", cloud2, Eigen::Vector4f::Zero(), Eigen::Quaternionf::Identity(), false, false);

            }
            break;
            case GO_DATA_MESSAGE_TYPE_SURFACE_POINT_CLOUD:
            {
                GoSurfacePointCloudMsg surfacePointCloudMsg = dataObj;
                unsigned int rowIdx, colIdx;

                double XResolution = NM_TO_MM(GoSurfacePointCloudMsg_XResolution(surfacePointCloudMsg));
                double YResolution = NM_TO_MM(GoSurfacePointCloudMsg_YResolution(surfacePointCloudMsg));
                double ZResolution = NM_TO_MM(GoSurfacePointCloudMsg_ZResolution(surfacePointCloudMsg));
                double XOffset = UM_TO_MM(GoSurfacePointCloudMsg_XOffset(surfacePointCloudMsg));
                double YOffset = UM_TO_MM(GoSurfacePointCloudMsg_YOffset(surfacePointCloudMsg));
                double ZOffset = UM_TO_MM(GoSurfacePointCloudMsg_ZOffset(surfacePointCloudMsg));

                printf("  Surface Point Cloud data width: %lu\n", (k32u)GoSurfacePointCloudMsg_Width(surfacePointCloudMsg));
                printf("  Surface Point Cloud data length: %lu\n", (k32u)GoSurfacePointCloudMsg_Length(surfacePointCloudMsg));

                //allocate memory if needed
                if (surfaceBuffer == NULL)
                {
                    surfaceBuffer = static_cast<CallOneTimes_B::ProfilePoint**> (malloc(GoSurfacePointCloudMsg_Length(surfacePointCloudMsg) * sizeof(CallOneTimes_B::ProfilePoint*)));

                    for (size_t j = 0; j < GoSurfacePointCloudMsg_Length(surfacePointCloudMsg); j++)
                    {
                        surfaceBuffer[j] = static_cast<CallOneTimes_B::ProfilePoint*>(malloc(GoSurfacePointCloudMsg_Width(surfacePointCloudMsg) * sizeof(CallOneTimes_B::ProfilePoint)));
                    }

                    surfaceBufferHeight = (k32u)GoSurfacePointCloudMsg_Length(surfacePointCloudMsg);
                }

                for (rowIdx = 0; rowIdx < GoSurfacePointCloudMsg_Length(surfacePointCloudMsg); rowIdx++)
                {
                    kPoint3d16s* data = GoSurfacePointCloudMsg_RowAt(surfacePointCloudMsg, rowIdx);

                    for (colIdx = 0; colIdx < GoSurfacePointCloudMsg_Width(surfacePointCloudMsg); colIdx++)
                    {
                        surfaceBuffer[rowIdx][colIdx].x = XOffset + XResolution * data[colIdx].x;
                        surfaceBuffer[rowIdx][colIdx].y = YOffset + YResolution * data[colIdx].y;

                        if (data[colIdx].z != INVALID_RANGE_16BIT)
                        {
                            surfaceBuffer[rowIdx][colIdx].z = ZOffset + ZResolution * data[colIdx].z;
                        }
                        else
                        {
                            surfaceBuffer[rowIdx][colIdx].z = INVALID_RANGE_DOUBLE;
                        }
                    }
                }
            }
            break;
            case GO_DATA_MESSAGE_TYPE_SURFACE_INTENSITY:
            {
                GoSurfaceIntensityMsg surfaceIntMsg = dataObj;
                unsigned int rowIdx, colIdx;
                double XResolution = NM_TO_MM(GoSurfaceIntensityMsg_XResolution(surfaceIntMsg));
                double YResolution = NM_TO_MM(GoSurfaceIntensityMsg_YResolution(surfaceIntMsg));
                double XOffset = UM_TO_MM(GoSurfaceIntensityMsg_XOffset(surfaceIntMsg));
                double YOffset = UM_TO_MM(GoSurfaceIntensityMsg_YOffset(surfaceIntMsg));

                printf("  Surface intensity width: %lu\n", (k32u)GoSurfaceIntensityMsg_Width(surfaceIntMsg));
                printf("  Surface intensity height: %lu\n", (k32u)GoSurfaceIntensityMsg_Length(surfaceIntMsg));

                //allocate memory if needed
                if (surfaceBuffer == NULL)
                {
                    surfaceBuffer = static_cast<CallOneTimes_B::ProfilePoint**> (malloc(GoSurfaceIntensityMsg_Length(surfaceIntMsg) * sizeof(CallOneTimes_B::ProfilePoint*)));
                    //                        surfaceBuffer[j] = static_cast<CallOneTimes::ProfilePoint*> (malloc(GoSurfaceMsg_Width(surfaceMsg) * sizeof(CallOneTimes::ProfilePoint)));

                    for (size_t j = 0; j < GoSurfaceIntensityMsg_Length(surfaceIntMsg); j++)
                    {
                        surfaceBuffer[j] = static_cast<CallOneTimes_B::ProfilePoint*>(malloc(GoSurfaceIntensityMsg_Width(surfaceIntMsg) * sizeof(CallOneTimes_B::ProfilePoint)));
                    }

                    surfaceBufferHeight = (k32u)GoSurfaceIntensityMsg_Length(surfaceIntMsg);
                }

                for (rowIdx = 0; rowIdx < GoSurfaceIntensityMsg_Length(surfaceIntMsg); rowIdx++)
                {
                    k8u* data = GoSurfaceIntensityMsg_RowAt(surfaceIntMsg, rowIdx);

                    // gocator transmits intensity data as an 8-bit grayscale image of identical width and height as the corresponding height map
                    for (colIdx = 0; colIdx < GoSurfaceIntensityMsg_Width(surfaceIntMsg); colIdx++)
                    {
                        surfaceBuffer[rowIdx][colIdx].x = XOffset + XResolution * colIdx;
                        surfaceBuffer[rowIdx][colIdx].y = YOffset + YResolution * rowIdx;
                        surfaceBuffer[rowIdx][colIdx].intensity = data[colIdx];
                    }

                }
            }
            break;

            }
        }
    }


}
void PolePieceMeasureWin::on_btnDisConnectCamera_B_clicked()//断开轮廓仪B
{
    startCameraTask(false, false);
}
void PolePieceMeasureWin::on_btnDisConnectCamera_clicked()
{
    startCameraTask(true, false);
}
void PolePieceMeasureWin::on_btnConnectCamera_clicked()
{
    startCameraTask(true, true);
    return;

    GoDataSet dataset = kNULL;

    if (GoSystem_ReceiveData(_callOneTimes->system, &dataset, RECEIVE_TIMEOUT) == kOK)
    {
        CallOneTimes::ProfilePoint** surfaceBuffer = NULL;
        k32u surfaceBufferHeight = 0;

        printf("Dataset count: %u\n", (k32u)GoDataSet_Count(dataset));
        for (size_t i = 0; i < GoDataSet_Count(dataset); ++i)
        {
            GoDataMsg dataObj = GoDataSet_At(dataset, i);
            switch (GoDataMsg_Type(dataObj))
            {
            case GO_DATA_MESSAGE_TYPE_STAMP:
            {
                GoStampMsg stampMsg = dataObj;
                printf("  Stamp Message batch count: %u\n\n", (k32u)GoStampMsg_Count(stampMsg));

                for (int j = 0; j < GoStampMsg_Count(stampMsg); j++)
                {
                    GoStamp* stamp = GoStampMsg_At(stampMsg, j);
                    printf("  Timestamp: %llu\n", stamp->timestamp);
                    printf("  Encoder position at leading edge: %lld\n", stamp->encoder);
                    printf("  Frame index: %llu\n", stamp->frameIndex);
                }
            }
            break;
            case GO_DATA_MESSAGE_TYPE_UNIFORM_SURFACE:
            {
                GoSurfaceMsg surfaceMsg = dataObj;
                unsigned int rowIdx, colIdx;

                double XResolution = NM_TO_MM(GoSurfaceMsg_XResolution(surfaceMsg));
                double YResolution = NM_TO_MM(GoSurfaceMsg_YResolution(surfaceMsg));
                double ZResolution = NM_TO_MM(GoSurfaceMsg_ZResolution(surfaceMsg));
                double XOffset = UM_TO_MM(GoSurfaceMsg_XOffset(surfaceMsg));
                double YOffset = UM_TO_MM(GoSurfaceMsg_YOffset(surfaceMsg));
                double ZOffset = UM_TO_MM(GoSurfaceMsg_ZOffset(surfaceMsg));

                printf("  Surface data width: %lu\n", (k32u)GoSurfaceMsg_Width(surfaceMsg));
                printf("  Surface data length: %lu\n", (k32u)GoSurfaceMsg_Length(surfaceMsg));

                //allocate memory if needed
                if (surfaceBuffer == NULL)
                {
                    surfaceBuffer = static_cast<CallOneTimes::ProfilePoint**>( malloc(GoSurfaceMsg_Length(surfaceMsg) * sizeof(CallOneTimes::ProfilePoint*)));

                    for (size_t j = 0; j < GoSurfaceMsg_Length(surfaceMsg); j++)
                    {
                        surfaceBuffer[j] = static_cast<CallOneTimes::ProfilePoint*> (malloc(GoSurfaceMsg_Width(surfaceMsg) * sizeof(CallOneTimes::ProfilePoint)));
                    }

                    surfaceBufferHeight = (k32u)GoSurfaceMsg_Length(surfaceMsg);
                }
                pcl::PointCloud<pcl::PointXYZ>::Ptr collectCloudPoint(new pcl::PointCloud<pcl::PointXYZ>);

                for (rowIdx = 0; rowIdx < GoSurfaceMsg_Length(surfaceMsg); rowIdx++)
                {
                    k16s* data = GoSurfaceMsg_RowAt(surfaceMsg, rowIdx);

                    for (colIdx = 0; colIdx < GoSurfaceMsg_Width(surfaceMsg); colIdx++)
                    {
                        // gocator transmits range data as 16-bit signed integers
                        // to translate 16-bit range data to engineering units, the calculation for each point is: 
                        //          X: XOffset + columnIndex * XResolution 
                        //          Y: YOffset + rowIndex * YResolution
                        //          Z: ZOffset + height_map[rowIndex][columnIndex] * ZResolution

                        surfaceBuffer[rowIdx][colIdx].x = XOffset + XResolution * colIdx;
                        surfaceBuffer[rowIdx][colIdx].y = YOffset + YResolution * rowIdx;


                        if (data[colIdx] != INVALID_RANGE_16BIT)
                        {
                            surfaceBuffer[rowIdx][colIdx].z = ZOffset + ZResolution * data[colIdx];
                        }
                        else
                        {
                            surfaceBuffer[rowIdx][colIdx].z = INVALID_RANGE_DOUBLE;
                        }
                        pcl::PointXYZ point;
                        point.x = static_cast<float>(colIdx* XResolution);
                        point.y = static_cast<float>(rowIdx * YResolution);
                        point.z = static_cast<float>(surfaceBuffer[rowIdx][colIdx].z);
                         collectCloudPoint->push_back(point);
                    }
                }
                pcl::PointCloud<pcl::PointXYZ>::Ptr clouds(new pcl::PointCloud<pcl::PointXYZ>);
                clouds = collectCloudPoint;
                pcl::PCLPointCloud2 cloud2;
                // pcl::toPCLPointCloud2(*cloud, cloud2);
                pcl::toPCLPointCloud2(*clouds, cloud2);
                QString filePath = "D:/project/PolePieceMeasure/PolePieceMeasureWin/x64/Release/ply/20251118.ply";
                int ret = pcl::io::savePLYFileBinary(filePath.toStdString(), *clouds);
               // int result = pcl::io::savePLYFile("D:/project/PolePieceMeasure/PolePieceMeasureWin/x64/Release/ply/20251118.ply", cloud2, Eigen::Vector4f::Zero(), Eigen::Quaternionf::Identity(), false, false);

            }
            break;
            case GO_DATA_MESSAGE_TYPE_SURFACE_POINT_CLOUD:
            {
                GoSurfacePointCloudMsg surfacePointCloudMsg = dataObj;
                unsigned int rowIdx, colIdx;

                double XResolution = NM_TO_MM(GoSurfacePointCloudMsg_XResolution(surfacePointCloudMsg));
                double YResolution = NM_TO_MM(GoSurfacePointCloudMsg_YResolution(surfacePointCloudMsg));
                double ZResolution = NM_TO_MM(GoSurfacePointCloudMsg_ZResolution(surfacePointCloudMsg));
                double XOffset = UM_TO_MM(GoSurfacePointCloudMsg_XOffset(surfacePointCloudMsg));
                double YOffset = UM_TO_MM(GoSurfacePointCloudMsg_YOffset(surfacePointCloudMsg));
                double ZOffset = UM_TO_MM(GoSurfacePointCloudMsg_ZOffset(surfacePointCloudMsg));

                printf("  Surface Point Cloud data width: %lu\n", (k32u)GoSurfacePointCloudMsg_Width(surfacePointCloudMsg));
                printf("  Surface Point Cloud data length: %lu\n", (k32u)GoSurfacePointCloudMsg_Length(surfacePointCloudMsg));

                //allocate memory if needed
                if (surfaceBuffer == NULL)
                {
                    surfaceBuffer = static_cast<CallOneTimes::ProfilePoint**> (malloc(GoSurfacePointCloudMsg_Length(surfacePointCloudMsg) * sizeof(CallOneTimes::ProfilePoint*)));

                    for (size_t j = 0; j < GoSurfacePointCloudMsg_Length(surfacePointCloudMsg); j++)
                    {
                        surfaceBuffer[j] = static_cast<CallOneTimes::ProfilePoint*>(malloc(GoSurfacePointCloudMsg_Width(surfacePointCloudMsg) * sizeof(CallOneTimes::ProfilePoint)));
                    }

                    surfaceBufferHeight = (k32u)GoSurfacePointCloudMsg_Length(surfacePointCloudMsg);
                }

                for (rowIdx = 0; rowIdx < GoSurfacePointCloudMsg_Length(surfacePointCloudMsg); rowIdx++)
                {
                    kPoint3d16s* data = GoSurfacePointCloudMsg_RowAt(surfacePointCloudMsg, rowIdx);

                    for (colIdx = 0; colIdx < GoSurfacePointCloudMsg_Width(surfacePointCloudMsg); colIdx++)
                    {
                        surfaceBuffer[rowIdx][colIdx].x = XOffset + XResolution * data[colIdx].x;
                        surfaceBuffer[rowIdx][colIdx].y = YOffset + YResolution * data[colIdx].y;

                        if (data[colIdx].z != INVALID_RANGE_16BIT)
                        {
                            surfaceBuffer[rowIdx][colIdx].z = ZOffset + ZResolution * data[colIdx].z;
                        }
                        else
                        {
                            surfaceBuffer[rowIdx][colIdx].z = INVALID_RANGE_DOUBLE;
                        }
                    }
                }
            }
            break;
            case GO_DATA_MESSAGE_TYPE_SURFACE_INTENSITY:
            {
                GoSurfaceIntensityMsg surfaceIntMsg = dataObj;
                unsigned int rowIdx, colIdx;
                double XResolution = NM_TO_MM(GoSurfaceIntensityMsg_XResolution(surfaceIntMsg));
                double YResolution = NM_TO_MM(GoSurfaceIntensityMsg_YResolution(surfaceIntMsg));
                double XOffset = UM_TO_MM(GoSurfaceIntensityMsg_XOffset(surfaceIntMsg));
                double YOffset = UM_TO_MM(GoSurfaceIntensityMsg_YOffset(surfaceIntMsg));

                printf("  Surface intensity width: %lu\n", (k32u)GoSurfaceIntensityMsg_Width(surfaceIntMsg));
                printf("  Surface intensity height: %lu\n", (k32u)GoSurfaceIntensityMsg_Length(surfaceIntMsg));

                //allocate memory if needed
                if (surfaceBuffer == NULL)
                {
                    surfaceBuffer = static_cast<CallOneTimes::ProfilePoint**> (malloc(GoSurfaceIntensityMsg_Length(surfaceIntMsg) * sizeof(CallOneTimes::ProfilePoint*)));
                    //                        surfaceBuffer[j] = static_cast<CallOneTimes::ProfilePoint*> (malloc(GoSurfaceMsg_Width(surfaceMsg) * sizeof(CallOneTimes::ProfilePoint)));

                    for (size_t j = 0; j < GoSurfaceIntensityMsg_Length(surfaceIntMsg); j++)
                    {
                        surfaceBuffer[j] = static_cast<CallOneTimes::ProfilePoint*>(malloc(GoSurfaceIntensityMsg_Width(surfaceIntMsg) * sizeof(CallOneTimes::ProfilePoint)));
                    }

                    surfaceBufferHeight = (k32u)GoSurfaceIntensityMsg_Length(surfaceIntMsg);
                }

                for (rowIdx = 0; rowIdx < GoSurfaceIntensityMsg_Length(surfaceIntMsg); rowIdx++)
                {
                    k8u* data = GoSurfaceIntensityMsg_RowAt(surfaceIntMsg, rowIdx);

                    // gocator transmits intensity data as an 8-bit grayscale image of identical width and height as the corresponding height map
                    for (colIdx = 0; colIdx < GoSurfaceIntensityMsg_Width(surfaceIntMsg); colIdx++)
                    {
                        surfaceBuffer[rowIdx][colIdx].x = XOffset + XResolution * colIdx;
                        surfaceBuffer[rowIdx][colIdx].y = YOffset + YResolution * rowIdx;
                        surfaceBuffer[rowIdx][colIdx].intensity = data[colIdx];
                    }

                }
            }
            break; 

            } 
        }  
    }  
}
void PolePieceMeasureWin::on_btnClearRecord_clicked()//清理日志
{
    ui->txtShowRecord->setPlainText("");    // 清空日志
}
void PolePieceMeasureWin::insertAtTop(QTextEdit* textEdit, const QString& text)
{
    QTextCursor cursor(textEdit->document());
    cursor.movePosition(QTextCursor::Start);  // 移动到文档开头
    cursor.insertText(text + "\n");           // 插入文本并换行
}
void  PolePieceMeasureWin::updateRecord(QString _str)
{
    //ui->txtShowRecord->addLog(_str,0);
    /*QDateTime currentDateTimeDepth = QDateTime::currentDateTime();
    QString currentTime = currentDateTimeDepth.toString(QStringLiteral("yyyy-MM-dd hh:mm:ss"));
    QFont f("Microsoft YaHei", 12);
    f.setBold(true);
    ui->txtShowRecord->setFont(f);
    insertAtTop(ui->txtShowRecord, currentTime + QStringLiteral(" ") + _str + QStringLiteral("..."));*/
    //ui->txtShowRecord->setFont(QFont("Microsoft YaHei", 15));   // 字体 + 字号
   // ui->txtShowRecord->insertPlainText(currentTime + " " + _str + "\n");
   // qInfo() << _str;
}
void PolePieceMeasureWin::RecordData(QString _str, int level)
{
    // 关闭过程中不再写日志控件，避免窗口销毁时 QTextDocument 被访问导致崩溃
    if (m_isClosing.load(std::memory_order_relaxed))
    {
        return;
    }

    // 将int等级转换为AlarmLevel枚举
    hgHMI_LogTextEdit::AlarmLevel alarmLevel = hgHMI_LogTextEdit::Info; // 默认Info
    switch (level) {
    case 1:
        alarmLevel = hgHMI_LogTextEdit::Warning;
        break;
    case 2:
        alarmLevel = hgHMI_LogTextEdit::Error;
        break;
    case 0:
    default:
        alarmLevel = hgHMI_LogTextEdit::Info;
        break;
    }

    // 调用自定义控件的日志添加函数
    ui->txtShowRecord->addLog(_str, alarmLevel);
    qInfo() << _str;
}
//PLC
void PolePieceMeasureWin::on_btnDisConnectPLC_clicked()//PLC 断开
{
    if (plc)
    {
        plc->stopPlcPolling();   // 先停实时轮询线程，再断开，避免跨线程操作 socket
        plc->disconnectPLC();
    }
    if (CommunicateUi != nullptr)
    {
        CommunicateUi->labelHMIConnectState_PLC->setText(QStringLiteral("unconnected"));
        CommunicateUi->labelHMIConnectState_PLC->setStyleSheet("color: red;");
    }
    InfoPLC.PLCConnectState = QStringLiteral("unconnected");
    RecordData(QStringLiteral("PLC断开连接成功")); //记录日志
    labelledPLC->setLedOn(false); //指示灯灭
}
void PolePieceMeasureWin::on_btnConnectPLC_clicked()//PLC 连接
{
    if (CommunicateUi == nullptr)
    {
        return;
    }
    const QString plcip = CommunicateUi->editServerIP_PLC->text().trimmed();
    const int plcport = CommunicateUi->editServerPort_PLC->text().trimmed().toInt();

    // 先校验 IP/端口，避免把无效地址交给 socket 后只得到一句 "Host not found"
    QHostAddress addr;
    if (plcip.isEmpty() || !addr.setAddress(plcip)
        || addr.protocol() != QAbstractSocket::IPv4Protocol)
    {
        RecordData(QStringLiteral("PLC连接失败：IP地址无效（%1）").arg(plcip), 2);
        CommunicateUi->labelHMIConnectState_PLC->setText(QStringLiteral("unconnected"));
        CommunicateUi->labelHMIConnectState_PLC->setStyleSheet("color: red;");
        return;
    }
    if (plcport <= 0 || plcport > 65535)
    {
        RecordData(QStringLiteral("PLC连接失败：端口号无效（%1）").arg(plcport), 2);
        CommunicateUi->labelHMIConnectState_PLC->setText(QStringLiteral("unconnected"));
        CommunicateUi->labelHMIConnectState_PLC->setStyleSheet("color: red;");
        return;
    }

    if (!plc)
    {
        plc = new Communication();
    }
    // 信号只连一次：Qt::UniqueConnection 保证重复点击也不会重复连接
   // connect(plc, &Communication::sendCommunicateMessage, this, &PolePieceMeasureWin::receiveCommunicateMessage, Qt::UniqueConnection);
   // connect(plc, &Communication::plcSignalsUpdated, this, &PolePieceMeasureWin::onPlcSignalsUpdated, Qt::UniqueConnection);

    // 实时轮询：连接、读 PLC->CCD、写 CCD->PLC、断线重连都在 Communication::run() 里完成
    const bool willRestart = !plc->isRunning()
        || plc->m_ip != plcip || plc->m_port != quint16(plcport);
    plc->startPlcPolling(plcip, quint16(plcport), 100);

    if (willRestart)
    {
        CommunicateUi->labelHMIConnectState_PLC->setText(QStringLiteral("connecting..."));
        CommunicateUi->labelHMIConnectState_PLC->setStyleSheet("color: orange;");
        RecordData(QStringLiteral("PLC实时轮询启动中...（%1:%2）").arg(plcip).arg(plcport)); //记录日志
    }
}

void PolePieceMeasureWin::receiveCommunicateMessage(const QString& msg)
{
    if (m_isClosing.load(std::memory_order_relaxed))
    {
        return;
    }
    if (msg.contains(QStringLiteral("PLC连接失败")))
    {
        labelledPLC->setLedOn(false); //指示灯灭
        if (CommunicateUi != nullptr)
        {
            CommunicateUi->labelHMIConnectState_PLC->setText(QStringLiteral("unconnected"));
            CommunicateUi->labelHMIConnectState_PLC->setStyleSheet("color: red;");
        }
        InfoPLC.PLCConnectState = QStringLiteral("unconnected");

    }
    if (msg.contains(QStringLiteral("PLC已连接")))
    {
        labelledPLC->setLedOn(true); //指示灯亮
        if (CommunicateUi != nullptr)
        {
            CommunicateUi->labelHMIConnectState_PLC->setText(QStringLiteral("connected"));
            CommunicateUi->labelHMIConnectState_PLC->setStyleSheet("color: green;");
        }
        InfoPLC.PLCConnectState = QStringLiteral("connected");
    }
    RecordData(msg);
}

void PolePieceMeasureWin::on_btnWritePLCReister_clicked()//写入值
{
    quint16 address = CommunicateUi->editWriteAdress->text().toInt(); // 要写入的值
    quint16 value = CommunicateUi->editWriteValue->text().toInt(); // 要写入的值
    int nRet = plc->writeValue(Communication::AreaDM, address, value); //写入寄存器::Area0, 0x0000, 0x0001); //写入寄存器
    if (nRet)
    {
        RecordData(QStringLiteral("写入寄存器地址成功：%1，值：%2").arg(address).arg(value)); //记录日志 
    }
    else
    {
        RecordData(QStringLiteral("写入寄存器地址失败：%1，值：%2").arg(address).arg(value)); //记录日志

    }


}
void PolePieceMeasureWin::on_btnReadPLCReister_clicked()//读取值
{
    quint16 address = CommunicateUi->editReadAdress->text().toInt(); // 要写入的值
    quint16 value = CommunicateUi->editReadValue->text().toInt(); // 要写入的值
    int nRet = plc->readValue(Communication::AreaDM, address, value); //读取寄存器::Area0, 0x0000, 0x0001); //读取寄存器
     if (nRet)
    {
         RecordData(QStringLiteral("读取寄存器地址成功：%1，值：%2").arg(address).arg(value)); //记录日志
		 CommunicateUi->editReadValue->setText(QString::number(value)); //显示读取的值
     }
    else
    {
         RecordData(QStringLiteral("读取寄存器地址失败：%1，值：%2").arg(address).arg(value)); //记录日志

    }
 }

void PolePieceMeasureWin::on_btnBatchWritePlc_clicked()//批量写入值
{
    quint16 address = CommunicateUi->editBatchWriteStartAdress->text().toInt(); // 要写入的起始地址值
    quint16 num = CommunicateUi->editBatchWriteNumPlc->text().toInt(); // 要写入的数量
	QVector<quint16> values(num); // 创建一个大小为 num 的 vector 来存储写入的值
	values[0] = CommunicateUi->editReadRegisterValue9->text().toInt();
	values[1] = CommunicateUi->editReadRegisterValue10->text().toInt();
	values[2] = CommunicateUi->editReadRegisterValue11->text().toInt();
	values[3] = CommunicateUi->editReadRegisterValue12->text().toInt();
	values[4] = CommunicateUi->editReadRegisterValue13->text().toInt();
	int nRet = plc->writeValues(Communication::AreaDM, address,  values); //批量写入寄存器::Area0, 0x0000, 0x0001); //写入寄存器
    if (nRet)
    {
        RecordData(QStringLiteral("批量写入寄存器地址成功：%1，值：%2").arg(address).arg(values[0])); //记录日志
        RecordData(QStringLiteral("批量写入寄存器地址成功：%1，值：%2").arg(address+1).arg(values[1])); //记录日志
        RecordData(QStringLiteral("批量写入寄存器地址成功：%1，值：%2").arg(address+2).arg(values[2])); //记录日志
        RecordData(QStringLiteral("批量写入寄存器地址成功：%1，值：%2").arg(address+3).arg(values[3])); //记录日志
        RecordData(QStringLiteral("批量写入寄存器地址成功：%1，值：%2").arg(address+4).arg(values[4])); //记录日志
    }
    else
    {
        RecordData(QStringLiteral("批量写入寄存器地址失败：%1，值：%2").arg(address).arg(values[0])); //记录日志
        RecordData(QStringLiteral("批量写入寄存器地址失败：%1，值：%2").arg(address+1).arg(values[1])); //记录日志
        RecordData(QStringLiteral("批量写入寄存器地址失败：%1，值：%2").arg(address+2).arg(values[2])); //记录日志
        RecordData(QStringLiteral("批量写入寄存器地址失败：%1，值：%2").arg(address+3).arg(values[3])); //记录日志
        RecordData(QStringLiteral("批量写入寄存器地址失败：%1，值：%2").arg(address+4).arg(values[4])); //记录日志
    }
}
void PolePieceMeasureWin::on_btnBatchReadPlc_clicked()//批量读取值
{
    quint16 address = CommunicateUi->editBatchReadStartAdress->text().toInt(); // 要读取的起始地址值
    quint16 num = CommunicateUi->editBatchReadNumPlc->text().toInt(); // 要读取的数量
	QVector<quint16> values(num); // 创建一个大小为 num 的 vector 来存储读取的值
	int nRet = plc->readValues(Communication::AreaDM, address,num, values); //批量读取寄存器::Area0, 0x0000, 0x0001); //读取寄存器
    if (nRet)
    {
		RecordData(QStringLiteral("批量读取寄存器地址成功：%1，值：%2").arg(address).arg(values[0])); //记录日志
		RecordData(QStringLiteral("批量读取寄存器地址成功：%1，值：%2").arg(address+1).arg(values[1])); //记录日志
		RecordData(QStringLiteral("批量读取寄存器地址成功：%1，值：%2").arg(address+2).arg(values[2])); //记录日志
		RecordData(QStringLiteral("批量读取寄存器地址成功：%1，值：%2").arg(address+3).arg(values[3])); //记录日志
		RecordData(QStringLiteral("批量读取寄存器地址成功：%1，值：%2").arg(address+4).arg(values[4])); //记录日志

        }
    else
	{
		RecordData(QStringLiteral("批量读取寄存器地址失败：%1，值：%2").arg(address).arg(values[0])); //记录日志
		RecordData(QStringLiteral("批量读取寄存器地址失败：%1，值：%2").arg(address+1).arg(values[1])); //记录日志
		RecordData(QStringLiteral("批量读取寄存器地址失败：%1，值：%2").arg(address+2).arg(values[2])); //记录日志
		RecordData(QStringLiteral("批量读取寄存器地址失败：%1，值：%2").arg(address+3).arg(values[3])); //记录日志
		RecordData(QStringLiteral("批量读取寄存器地址失败：%1，值：%2").arg(address+4).arg(values[4])); //记录日志
    }
    //editReadRegisterValue1
	CommunicateUi->editReadRegisterValue1->setText(QString::number(values[0]));
	CommunicateUi->editReadRegisterValue2->setText(QString::number(values[1]));
	CommunicateUi->editReadRegisterValue3->setText(QString::number(values[2]));
	CommunicateUi->editReadRegisterValue4->setText(QString::number(values[3]));
	CommunicateUi->editReadRegisterValue5->setText(QString::number(values[4]));

}
void PolePieceMeasureWin::slotReceiveOuMoRon(QVector<quint16> val)
{



}
//图形化显示
void PolePieceMeasureWin::on_btnLoadPointsToExcel_clicked()
{

    // 打开文件选择对话框，支持的格式为PLY和PCD
    QString fileName = QFileDialog::getOpenFileName(this, QStringLiteral("Open Point Cloud File"), "", QStringLiteral("Point Cloud Files (*.ply *.pcd)"));

    // 如果未选择文件，则返回
    if (fileName.isEmpty()) {
        return;
    }

    // 获取文件扩展名，以区分文件格式
    QFileInfo fileInfo(fileName);
    QString ext = fileInfo.suffix().toLower(); 
  
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

    // 根据扩展名加载相应格式的点云文件
    int result = -1;
    if (ext == "ply")
    {
        result = pcl::io::loadPLYFile<pcl::PointXYZ>(fileName.toStdString(), *cloud);
    }
    else if (ext == "pcd")
    {
        result = pcl::io::loadPCDFile<pcl::PointXYZ>(fileName.toStdString(), *cloud);
    }
    else
    {
        return;
    }

    // 检查文件加载是否成功
    if (result != 0)
    {
        QMessageBox::critical(this, QStringLiteral("Error"), QStringLiteral("无法打开点云文件（路径需要全英文）"));
        return;
    }

    ////// 设置暗色背景
    //ui->widget_3DView->setBackgroundColor(QColor(30, 30, 30));         // 深色背景
    //ui->widget_3DView->setAxisColor(Qt::white);                        // 坐标轴白色
    //ui->widget_3DView->setGridColor(QColor(100, 100, 100));            // 网格线暗灰色
    //ui->widget_3DView->setTickLabelColor(Qt::white);                   // 刻度标签白色
    //ui->widget_3DView->setAuxiliaryLineColor(QColor(255, 128, 0));     // 辅助线橙色
    //ui->widget_3DView->setPointColor(Qt::cyan);                        // 点云颜色青色
    //ui->widget_3DView->setHighlightColor(Qt::yellow);                  // 选中点黄色
    //
    //// 设置参数
    //ui->widget_3DView->setMargins(50, 20, 20, 40);           // 整体边距
    //ui->widget_3DView->setPointRadius(3);                     // 普通点大小稍大
    //ui->widget_3DView->setHighlightRadius(4);                 // 高亮点大小
    //ui->widget_3DView->setTickLabelFontSize(8);               // 刻度标签字体大小
    //ui->widget_3DView->setTickLabelDecimals(1);               // 保留1位小数
    //ui->widget_3DView->setNumMainTicks(10);                    // 主刻度数
    //ui->widget_3DView->setNumSubTicks(4);                      // 副刻度数
    //ui->widget_3DView->setMarginPointCloud(0.01);              // 点云边距留白比例 1%
    
    //ui->widget_3DView->setPointCloud(cloud);
    //ui->widget_3DView->setTheme(1);
    //ui->widget_3DView->setTickLabelDecimals(4);               // 保留1位小数
    //// 添加自定义点，颜色绿色，半径8
    //QVector<QPointF> customPts;
    //customPts << QPointF(4.67, 0.17) << QPointF(4.72, 0.17) << QPointF(4.69, 0.1627);
    //ui->widget_3DView->addCustomPoints(customPts, Qt::green, 6);

 }

//通信新增
// 每轮 PLC->CCD 读取完成后触发（Communication 在工作线程发信号，这里在 UI 线程执行）
void PolePieceMeasureWin::onPlcSignalsUpdated()
{
    if (m_isClosing.load(std::memory_order_relaxed))
        return;
    if (!plc)
        return;
   // RecordData(QStringLiteral("PLC连接成功（已收到PLC信号）"));
    const Communication::PlcSignals sig = plc->lastSignals();
    m_plcSignals = sig;


   // if (qAbs(sig.cam1Done - 10.0f) < 1e-6)
   // {
   //     //开始采集信号
   //     if (!m_startSignalHandled_A)
   //     {      // 第一次收到
   //         m_startSignalHandled_A = true;  // 标记已处理
   //         m_endSignalHandled_A = false;
			//RecordData(QStringLiteral("相机1开始采集信号触发"));
   //     }
   // }
   //  if (qAbs(sig.cam2Done - 10.0f) < 1e-6)
   // {
   //     //结束采集信号
   //     if (!m_startSignalHandled_B)
   //     {      // 第一次收到
   //         m_endSignalHandled_B = false;  // 标记已处理
   //         m_startSignalHandled_B = true;
			//RecordData(QStringLiteral("相机2开始采集信号触发"));
   //     }
   // }
 //   else if(qAbs(sig.cam1Done - 10.0f) < 1e-6)
 //   {
 //       if(!m_endSignalHandled_A)
 //       {
 //           m_startSignalHandled_A = false;
 //           m_endSignalHandled_A = true;
	//		RecordData(QStringLiteral("相机1采集完成信号触发"));
 //       }
	//}else if( qAbs(sig.cam2Done - 10.0f) < 1e-6)
 //   {
 //       if(!m_endSignalHandled_B)
 //       {
 //           m_startSignalHandled_B = false;
 //           m_endSignalHandled_B = true;
	//		RecordData(QStringLiteral("相机2采集完成信号触发"));
 //       }
	//}


   // return;
    // 连接指示灯/状态：第一次收到数据即视为已连接
   /* static bool firstData = true;
    if (firstData)
    {
        firstData = false;
        CommunicateUi->labelHMIConnectState_PLC->setText(QStringLiteral("connected"));
        CommunicateUi->labelHMIConnectState_PLC->setStyleSheet("color: green;");
        InfoPLC.PLCConnectState = QStringLiteral("connected");
        labelledPLC->setLedOn(true);
        RecordData(QStringLiteral("PLC连接成功（已收到PLC信号）"));
    }*/

    // 触发信号：0默认 / 10触发 / 11点检 / 20仅采图不判定
    static float lastCam1Trigger = -1.0f;
    static float lastCam2Trigger = -1.0f;
    const bool cam1TriggerChanged = !qFuzzyCompare(sig.cam1Trigger + 1.0f, lastCam1Trigger + 1.0f);
    const bool cam2TriggerChanged = !qFuzzyCompare(sig.cam2Trigger + 1.0f, lastCam2Trigger + 1.0f);
    if (cam1TriggerChanged)
    {
        lastCam1Trigger = sig.cam1Trigger;
        RecordData(QStringLiteral("相机1触发信号=%1").arg(sig.cam1Trigger));
    }
    if (cam2TriggerChanged)
    {
        lastCam2Trigger = sig.cam2Trigger;
        RecordData(QStringLiteral("相机2触发信号=%1").arg(sig.cam2Trigger));
    }
    //return;
    // 产品型号变化
    static QString lastModel;
    if (sig.productModel != lastModel)
    {
        lastModel = sig.productModel;
        RecordData(QStringLiteral("产品型号=%1").arg(lastModel));
    }

    // TODO: 在这里按触发值接业务：
    //   10 -> 开始采集/处理，处理完调用 plcWriteCamResult(1 或 2, 10.0f, 结果码) 回写
    //   11 -> 点检
    //   20 -> 只采图，不做数据判定
    // 3D 出现 NG 时可用 sig.cacheEncoder1 / sig.cacheEncoder2 取缓存位实时编码值
    bool  TD1 = false;
    bool TD2 = false;
    if (cam1TriggerChanged && qAbs(lastCam1Trigger - 10.0f) < 1e-6)
    {
        if (ensureCameraConnected(true))
        {
            //记录一下缓存距离
            _callOneTimes->class_A_B.Result_A.Number_CameraHuanCunDis= m_plcSignals.cacheEncoder1;// 

            _callOneTimes->class_A_B.Result_A.Number_CameraCaptures++;//相机采集次数
            _callOneTimes->class_A_B.State_A = CallOneTimes::SYS_GRAB_SEND;//相机A发送系统状态
            plc->setCamera1Command(10.0f, 0.0f);//开始检测：D2314写10，D2316先清0
            send2DVisionCommand(QStringLiteral("3D1,POSITION,%1end").arg(_callOneTimes->class_A_B.Result_A.Number_CameraCaptures));
            RecordData(QStringLiteral("A发送给HMI:")+QStringLiteral("3D1,POSITION,%1end").arg(_callOneTimes->class_A_B.Result_A.Number_CameraCaptures));
           // on_btnStartCollectPoint_A_clicked(); 
            onbtnStartCollectPointClicked(); 
        }
    }
     if (cam2TriggerChanged && qAbs(lastCam2Trigger - 10.0f) < 1e-6)
    {
        if (ensureCameraConnected(false))
        {
            _callOneTimes->class_A_B.Result_B.Number_CameraHuanCunDis = m_plcSignals.cacheEncoder2; //记录一下缓存距离
            _callOneTimes->class_A_B.Result_B.Number_CameraCaptures++;//相机采集次数
            _callOneTimes->class_A_B.State_B = CallOneTimes::SYS_GRAB_SEND;//相机B发送系统状态
            plc->setCamera2Command(10.0f, 0.0f);//开始检测：D2318写10，D2320先清0
            send2DVisionCommand(QStringLiteral("3D2,POSITION,%1end").arg(_callOneTimes->class_A_B.Result_B.Number_CameraCaptures)); 
            RecordData(QStringLiteral("B发送给HMI:") + QStringLiteral("3D2,POSITION,%1end").arg(_callOneTimes->class_A_B.Result_B.Number_CameraCaptures));
            //记录一下缓存距离
             onbtnStartCollectPointClicked_B(); 
        }
         
    }
    //执行点检
    if (cam1TriggerChanged && qAbs(lastCam1Trigger - 11.0f) < 1e-6)
    {
        if (ensureCameraConnected(true))
        {
            dianjian_A = true;
            //记录一下缓存距离
            _callOneTimes->class_A_B.Result_A.Number_CameraHuanCunDis= m_plcSignals.cacheEncoder1;//  
            _callOneTimes->class_A_B.Result_A.Number_CameraCaptures++;//相机采集次数
            _callOneTimes->class_A_B.State_A = CallOneTimes::SYS_GRAB_SEND;//相机A发送系统状态
            plc->setCamera1Command(10.0f, 0.0f);//开始检测：D2314写10，D2316先清0
            onbtnStartCollectPointClicked();
        }
      }
     if (cam2TriggerChanged && qAbs(lastCam2Trigger - 11.0f) < 1e-6)
    {
        if (ensureCameraConnected(false))
        {
            dianjian_B = true;
            _callOneTimes->class_A_B.Result_B.Number_CameraHuanCunDis = m_plcSignals.cacheEncoder2; //记录一下缓存距离
            _callOneTimes->class_A_B.Result_B.Number_CameraCaptures++;//相机采集次数
            _callOneTimes->class_A_B.State_B = CallOneTimes::SYS_GRAB_SEND;//相机B发送系统状态
            plc->setCamera2Command(10.0f, 0.0f);//开始检测：D2318写10，D2320先清0 
            onbtnStartCollectPointClicked_B(); 
        }
    }
   
}

// 相机结果回写 PLC（相机1：D2314/D2316，相机2：D2318/D2320）
// startValue：启动信号，OK=10 / NG=11
// resultValue：结果信号，OK=10 / 槽深槽宽均NG=11 / 单独槽深NG=12 / 单独槽宽NG=13
void PolePieceMeasureWin::plcWriteCamResult(int cameraIndex, float startValue, float resultValue)
{
    if (!plc)
        return;

    if (cameraIndex == 1)
        plc->setCamera1Command(startValue, resultValue);
    else
        plc->setCamera2Command(startValue, resultValue);
}
bool PolePieceMeasureWin::send2DVisionCommand(const QString& command)
{
    // 检测中文
    static const QRegularExpression chineseRe(QStringLiteral("[\\x{4E00}-\\x{9FFF}\\x{3400}-\\x{4DBF}\\x{F900}-\\x{FAFF}]"));
    QRegularExpressionMatch match = chineseRe.match(command);
    if (match.hasMatch()) {
        QString tip = QStringLiteral("指令中不能包含中文信息：\"%1\"").arg(match.captured(0));
        RecordData(tip, 2);
        return false;
    }
       
    if (command.isEmpty())
    {
        return false;
    }

    bool ret = writeSocketServerData(command.toUtf8());//给socket服务器写入数据
    if (ret)
    {
        RecordData(QStringLiteral("发送消息：%1").arg(command), 0);
		return true;
    }
    else
    {
        RecordData(QStringLiteral("发送消息失败：%1").arg(command), 2);
		return false;
    }
   // bool t = send2DVisionCommand("3D1, POSITION, 1\r\n");

}

