#include "Communication.h"
#include <cstring>
#include <QElapsedTimer>
//#include "ui_Communication.h"

namespace
{
	// FINS/TCP 命令码
	//const quint32 FinsTcpCommand_Connect = 0x00000000;    // 连接请求
	//const quint32 FinsTcpCommand_FinsFrame = 0x00000002;  // FINS 帧发送
	const quint32 FinsTcpCommand_Connect = 0x00000000;    // 连接请求
	const quint32 FinsTcpCommand_ConnectR = 0x00000001;    // 连接应答
	const quint32 FinsTcpCommand_FinsFrame = 0x00000002;    // FINS 帧发送

	// 大端追加 16 位
	void appendU16(QByteArray& buf, quint16 value)
	{
		buf.append(char((value >> 8) & 0xFF));
		buf.append(char(value & 0xFF));
	}

	// 大端追加 32 位
	void appendU32(QByteArray& buf, quint32 value)
	{
		buf.append(char((value >> 24) & 0xFF));
		buf.append(char((value >> 16) & 0xFF));
		buf.append(char((value >> 8) & 0xFF));
		buf.append(char(value & 0xFF));
	}

	

	// 大端读取 32 位（调用前需保证 buf 至少有 4 字节，调用处用 mid 截取）
	quint32 readU32(const QByteArray& buf)
	{
		return (quint32(quint8(buf.at(0))) << 24)
			| (quint32(quint8(buf.at(1))) << 16)
			| (quint32(quint8(buf.at(2))) << 8)
			| quint32(quint8(buf.at(3)));
	}


	// IEEE754 位模式 <-> 欧姆龙 DM 里的 REAL（低字在前）
	quint16 realLowWord(float value)
	{
		quint32 raw = 0;
		memcpy(&raw, &value, sizeof(raw));
		return quint16(raw & 0xFFFF);
	}

	quint16 realHighWord(float value)
	{
		quint32 raw = 0;
		memcpy(&raw, &value, sizeof(raw));
		return quint16((raw >> 16) & 0xFFFF);
	}

	float wordsToReal(quint16 lowWord, quint16 highWord)
	{
		const quint32 raw = quint32(lowWord) | (quint32(highWord) << 16);
		float value = 0.0f;
		memcpy(&value, &raw, sizeof(value));
		return value;
	}
}

	// 逐字节比较两个 quint16 序列，避免实例化 QVector::operator==
	// （Qt5 的该函数会用到 MSVC 弃用的 stdext::make_checked_array_iterator，触发 STL4043）
	bool sameWords(const QVector<quint16>& a, const QVector<quint16>& b)
	{
		if (a.size() != b.size())
			return false;
		if (a.isEmpty())
			return true;
		return memcmp(a.constData(), b.constData(), size_t(a.size()) * sizeof(quint16)) == 0;
	}


Communication::Communication(void)
{  
	m_sock = nullptr;   // socket 延迟到真正使用它的线程里创建（见 ensureSocket()）
}

Communication::~Communication(void)
{
	requestInterruption();
	if (!wait(3000))
	{
		if (m_sock != nullptr)
			m_sock->abort();
		wait(1000);
	}
	disconnectPLC();

	// socket 故意不设 parent（为了能 moveToThread），这里手动释放
	if (m_sock != nullptr)
	{
		m_sock->abort();
		delete m_sock;
		m_sock = nullptr;
	}
}
void Communication::run()
{
	// ==================== 通讯表（华工-蚀刻机视觉通讯-20260416 / "3D通讯"页） ====================
	// PLC -> CCD（读）
	//   D2300 REAL 相机1触发   D2302 REAL 相机2触发
	//   D2304 REAL 相机1完成   D2306 REAL 相机2完成     => 连续 8 字：D2300~D2307
	//   D2330 REAL 缓存位1编码值 D2332 REAL 缓存位2编码值 => 连续 4 字：D2330~D2333
	//   D10000 String 产品型号
	// CCD -> PLC（写）
	//   D2312 心跳 / D2314 相机1启动 / D2316 相机1结果 / D2318 相机2启动 / D2320 相机2结果
	//   => 连续 10 字：D2312~D2321
	const quint16 kAddrTriggerDone = 2300;    // 4 个 REAL
	const quint16 kAddrCacheEncoder = 2330;   // 2 个 REAL
	const quint16 kAddrHeartbeat = 2312;      // 5 个 REAL
	const quint16 kAddrProductModel = 10000;  // String

	const float kCamOk = 10.0f;               // 触发/完成/OK 的取值
	const float kCamNg = 11.0f;   // 仅作说明；NG 值由界面回写，避免 C4189
	Q_UNUSED(kCamNg);

	ensureSocket();                           // socket 必须属于本线程

	bool connected = false;
	int  failCount = 0;
	int  backoffMs = 500;
	QElapsedTimer beatTimer;
	beatTimer.start();
	QElapsedTimer modelTimer;
	modelTimer.start();
	QVector<quint16> lastOut;                 // 上次写给 PLC 的 10 个字
	QString lastModel;
	// 上次实际写出的启动值：用于"写过了才清"，避免 PLC 完成信号尚未复位时把新启动值提前清掉
	float lastSentCam1Start = 0.0f;
	float lastSentCam2Start = 0.0f;
	// 上次实际写出的结果值：用于"写过了才清"，避免结果还没写出去就被下降沿清掉
	float lastSentCam1Result = 0.0f;
	float lastSentCam2Result = 0.0f;
	// 上一轮的触发值：结果只在触发信号下降沿（非0 -> 0）清零
	float lastTriggerCam1 = 0.0f;
	float lastTriggerCam2 = 0.0f;

	m_pollingActive = true;

	while (!isInterruptionRequested())
	{
		QElapsedTimer cycle;
		cycle.start();

		// 先处理界面线程排队的手动读/写（本线程独占 socket）
		processPendingManualRequest();

		// ---------------- 1. 连接 / 断线自动重连（指数退避） ----------------
		if (!connected)
		{
			if (m_ip.isEmpty())
			{
				m_lastError = QStringLiteral("PLC IP 未设置");
				emit sendCommunicateMessage(QStringLiteral("PLC连接失败：%1").arg(m_lastError)); 
				QThread::msleep(500);
				continue;
			}
			if (!connectPLCInternal(m_ip, m_port, qBound(500, m_timeoutMs, 2000),
				m_serverNode, m_clientNode, false))
			{
				emit sendCommunicateMessage(QStringLiteral("PLC连接失败：%1").arg(m_lastError));
				QThread::msleep(backoffMs);
				backoffMs = qMin(backoffMs * 2, 5000);
				continue;
			}
			connected = true;
			failCount = 0;
			backoffMs = 500;

			// 连接成功后先把 PLC 侧的信号寄存器清零，避免残留上一次的值：
			//   D2300~D2307：相机1/2触发(D2300/D2302) + 相机1/2完成(D2304/D2306)
			//   D2314~D2321：相机1/2启动(D2314/D2318) + 相机1/2结果(D2316/D2320)
			const QVector<quint16> zeroWords(8, 0);
			if (!writeValues(AreaDM, kAddrTriggerDone, zeroWords, m_timeoutMs) ||
				!writeValues(AreaDM, quint16(kAddrHeartbeat + 2), zeroWords, m_timeoutMs))
				emit sendCommunicateMessage(QStringLiteral("PLC连接后清零寄存器失败：%1").arg(m_lastError));

			// 同步清空本机待写出的相机命令，避免下一轮又把旧值写回去
			{
				QMutexLocker lock(&m_dataMutex);
				m_commands.cam1Start = 0.0f;
				m_commands.cam1Result = 0.0f;
				m_commands.cam2Start = 0.0f;
				m_commands.cam2Result = 0.0f;
			}
			lastSentCam1Start = 0.0f;
			lastSentCam2Start = 0.0f;
			lastSentCam1Result = 0.0f;
			lastSentCam2Result = 0.0f;
			lastTriggerCam1 = 0.0f;
			lastTriggerCam2 = 0.0f;
			lastOut.clear();

			emit sendCommunicateMessage(QStringLiteral("PLC已连接：%1:%2（PLC节点=%3，本机节点=%4）")
				.arg(m_ip).arg(m_port).arg(m_serverNode).arg(m_clientNode));
		}
		
		QString err;

		// ---------------- 2. 读 PLC -> CCD ----------------
		// 2.1 触发/完成信号：D2300/2302/2304/2306 一次读回 8 个字
		QVector<float> trigDone;
		if (!readReals(AreaDM, kAddrTriggerDone, 4, trigDone, m_timeoutMs))
			err = QStringLiteral("读 D2300~D2307（触发/完成）失败：%1").arg(m_lastError);
		else
		{
			/*QString v1 = QStringLiteral("批量读取寄存器地址成功：%1，值：%2").arg(kAddrTriggerDone).arg(trigDone[0]) ;
			QString v2 = QStringLiteral("批量读取寄存器地址成功：%1，值：%2").arg(kAddrTriggerDone+2).arg(trigDone[1]) ;;
			QString v3 = QStringLiteral("批量读取寄存器地址成功：%1，值：%2").arg(kAddrTriggerDone+4).arg(trigDone[2]) ;;
			QString v4 = QStringLiteral("批量读取寄存器地址成功：%1，值：%2").arg(kAddrTriggerDone+6).arg(trigDone[3]) ;;
			emit sendCommunicateMessage(v1+"\r\n"+ v2 + "\r\n"+ v3 + "\r\n"+ v4 + "\r\n");*/
		}
		// 2.2 缓存位实时编码值：D2330~D2333
		QVector<float> encoders;
		if (err.isEmpty() && !readReals(AreaDM, kAddrCacheEncoder, 2, encoders, m_timeoutMs))
			err = QStringLiteral("读 D2330~D2333（缓存编码值）失败：%1").arg(m_lastError);

		// 2.3 产品型号：变化不频繁，1 秒刷新一次即可
		QString model = lastModel;
		if (err.isEmpty() && modelTimer.elapsed() >= 1000)
		{
			QString fresh;
			if (readString(AreaDM, kAddrProductModel, m_modelStringWords, fresh, m_timeoutMs))
			{
				model = fresh;
				lastModel = fresh;
			}
			else
			{
				err = QStringLiteral("读 D10000（产品型号）失败：%1").arg(m_lastError);
			}
			modelTimer.restart();
		}

		// 2.4 完成信号应答：读到 D2304/D2306 = 10 后写 0 清零
		//     一个 REAL 占 2 字，写 2 字即可整体清零；两个同时完成时一次写 D2304~D2307，
		//     不能并入 D2312 批次，否则会写穿到 D2308~D2311（不属于本软件的地址）
		if (err.isEmpty())
		{
			QVector<quint16> doneZeros;
			int doneAddr = int(kAddrTriggerDone) + 4;   // D2304 相机1完成
			if (trigDone.value(2) == kCamOk)
			{
				doneZeros.append(0);
				doneZeros.append(0);
			}
			if (trigDone.value(3) == kCamOk)
			{
				if (doneZeros.isEmpty())
					doneAddr = int(kAddrTriggerDone) + 6;   // D2306 相机2完成
				doneZeros.append(0);
				doneZeros.append(0);
			}
			if (!doneZeros.isEmpty() &&
				!writeValues(AreaDM, quint16(doneAddr), doneZeros, m_timeoutMs))
				err = QStringLiteral("清完成信号 D%1~D%2 失败：%3")
					.arg(doneAddr)
					.arg(doneAddr + doneZeros.size() - 1)
					.arg(m_lastError);
		}

		// 2.5 失败处理：连续 3 轮失败就重连（sendFinsFrame 出错时会 abort，这里要重新连）
		if (!err.isEmpty())
		{
			emit sendCommunicateMessage(err);
			if (!isConnected())
				connected = false;
			if (++failCount >= 3)
			{
				disconnectPLC();
				connected = false;
				failCount = 0;
				emit sendCommunicateMessage(QStringLiteral("PLC通信异常，准备重连"));
			}
			QThread::msleep(qBound(20, m_intervalMs, 1000));
			continue;
		}
		failCount = 0;

		// 2.6 缓存快照 + 通知界面
		PlcSignals sig;
		sig.cam1Trigger = trigDone.value(0);   // D2300
		sig.cam2Trigger = trigDone.value(1);   // D2302
		sig.cam1Done = trigDone.value(2);      // D2304
		sig.cam2Done = trigDone.value(3);      // D2306
		sig.cacheEncoder1 = encoders.value(0); // D2330
		sig.cacheEncoder2 = encoders.value(1); // D2332
		sig.productModel = model;              // D10000
		sig.stamp = QDateTime::currentDateTime();
		{
			QMutexLocker lock(&m_dataMutex);
			m_signals = sig;
		}
		emit plcSignalsUpdated();

		// ---------------- 3. 写 CCD -> PLC（D2312~D2321 一帧写完） ----------------
		PlcCommands cmd;
		{
			QMutexLocker lock(&m_dataMutex);
			cmd = m_commands;
		}
		const PlcCommands snapshot = cmd;   // 本轮快照：写回时用于判断界面是否又改了值

		// 3.1 心跳：默认 0，每 1 秒给一次 1（保持一个轮询周期）
		cmd.heartbeat = (quint64(beatTimer.elapsed() % 1000) < quint64(qMax(20, m_intervalMs))) ? 1.0f : 1.0f;

		// 3.2 "谁写谁清"：PLC 握手完成后把本机写的信号清掉
		// 启动值必须确实写出过（lastSent 非 0）才允许清，否则 PLC 完成信号还没复位时
		// 会把界面刚设置、尚未写入的启动值(10)提前清掉，导致永远写不进 D2314/D2318。
		// PLC完成信号D2304/D2306=10时：同时清启动(D2314/D2318)和结果(D2316/D2320)；
		// 结果另外保留触发下降沿兜底清零，避免完成信号丢失时结果一直挂在寄存器里。
		const bool cam1TriggerFell = lastTriggerCam1 != 0.0f && sig.cam1Trigger == 0.0f;
		const bool cam2TriggerFell = lastTriggerCam2 != 0.0f && sig.cam2Trigger == 0.0f;
		bool clearCam1Start = false;
		bool clearCam2Start = false;
		bool clearCam1Result = false;
		bool clearCam2Result = false;
		if (m_autoClearCommands)
		{
			// PLC完成信号D2304/D2306=10：清启动信号(D2314/D2318)和结果信号(D2316/D2320)
			if (sig.cam1Done == kCamOk)
			{
				if (lastSentCam1Start != 0.0f)
				{
					cmd.cam1Start = 0.0f;
					clearCam1Start = true;
				}
				if (lastSentCam1Result != 0.0f)
				{
					cmd.cam1Result = 0.0f;
					clearCam1Result = true;
				}
			}
			if (sig.cam2Done == kCamOk)
			{
				if (lastSentCam2Start != 0.0f)
				{
					cmd.cam2Start = 0.0f;
					clearCam2Start = true;
				}
				if (lastSentCam2Result != 0.0f)
				{
					cmd.cam2Result = 0.0f;
					clearCam2Result = true;
				}
			}
			// 触发信号下降沿兜底：清上次结果
			if (cam1TriggerFell && lastSentCam1Result != 0.0f)
			{
				cmd.cam1Result = 0.0f;
				clearCam1Result = true;
			}
			if (cam2TriggerFell && lastSentCam2Result != 0.0f)
			{
				cmd.cam2Result = 0.0f;
				clearCam2Result = true;
			}
		}
		lastTriggerCam1 = sig.cam1Trigger;
		lastTriggerCam2 = sig.cam2Trigger;

		// 3.3 组帧：5 个 REAL，低字在前
		QVector<quint16> out;
		out.reserve(10);
		out.append(realLowWord(cmd.heartbeat));  out.append(realHighWord(cmd.heartbeat));   // D2312
		out.append(realLowWord(cmd.cam1Start));  out.append(realHighWord(cmd.cam1Start));   // D2314
		out.append(realLowWord(cmd.cam1Result)); out.append(realHighWord(cmd.cam1Result));  // D2316
		out.append(realLowWord(cmd.cam2Start));  out.append(realHighWord(cmd.cam2Start));   // D2318
		out.append(realLowWord(cmd.cam2Result)); out.append(realHighWord(cmd.cam2Result));  // D2320

		// 3.4 内容没变就不发，减少 PLC 负载（心跳每秒必变，所以至少 1 次/秒）
		if (!sameWords(out, lastOut))
		{
			if (!writeValues(AreaDM, kAddrHeartbeat, out, m_timeoutMs))
			{
				emit sendCommunicateMessage(QStringLiteral("写 D2312~D2321 失败：%1").arg(m_lastError));
				if (!isConnected())
					connected = false;
				if (++failCount >= 3)
				{
					disconnectPLC();
					connected = false;
					failCount = 0;
				}
			}
			else
			{
				lastOut = out;
				{
					// 只合并本线程负责的字段，且"值没被界面改过"才覆盖（CAS），
					// 避免把界面在写 PLC 期间新设置的相机命令覆盖丢失
					QMutexLocker lock(&m_dataMutex);
					m_commands.heartbeat = cmd.heartbeat;
					if (clearCam1Start && qFuzzyCompare(m_commands.cam1Start + 1.0f, snapshot.cam1Start + 1.0f))
						m_commands.cam1Start = 0.0f;
					if (clearCam2Start && qFuzzyCompare(m_commands.cam2Start + 1.0f, snapshot.cam2Start + 1.0f))
						m_commands.cam2Start = 0.0f;
					if (clearCam1Result && qFuzzyCompare(m_commands.cam1Result + 1.0f, snapshot.cam1Result + 1.0f))
						m_commands.cam1Result = 0.0f;
					if (clearCam2Result && qFuzzyCompare(m_commands.cam2Result + 1.0f, snapshot.cam2Result + 1.0f))
						m_commands.cam2Result = 0.0f;
				}
				lastSentCam1Start = cmd.cam1Start;
				lastSentCam2Start = cmd.cam2Start;
				lastSentCam1Result = cmd.cam1Result;
				lastSentCam2Result = cmd.cam2Result;

				/*emit sendCommunicateMessage(QStringLiteral(
					"批量写入 D2312~D2321 成功：心跳=%1，相机1启动=%2，相机1结果=%3，相机2启动=%4，相机2结果=%5")
					.arg(cmd.heartbeat).arg(cmd.cam1Start).arg(cmd.cam1Result)
					.arg(cmd.cam2Start).arg(cmd.cam2Result));*/
			}
		}

		// ---------------- 4. 周期控制（可被 stopPlcPolling() 打断） ----------------
		for (int waited = int(cycle.elapsed()); waited < m_intervalMs && !isInterruptionRequested(); waited += 10)
		{
			QMutexLocker locker(&m_manualMutex);
			if (m_pendingManual != nullptr)
				break;                    // 有手动读/写排队，立即进入下一轮处理
			m_manualCond.wait(&m_manualMutex, 10);
		}
	}

	if (connected)
		disconnectPLC();
	m_pollingActive = false;
	failPendingManualRequest(QStringLiteral("PLC实时轮询已停止"));
}

// 连接欧姆龙PLC（FINS/TCP，本软件作为客户端）
bool Communication::connectPLC(const QString& ip, quint16 port, int timeoutMs,
	quint8 serverNode, quint8 clientNode)
{
	return connectPLCInternal(ip, port, timeoutMs, serverNode, clientNode, true);
}

bool Communication::connectPLCInternal(const QString& ip, quint16 port, int timeoutMs,
	quint8 serverNode, quint8 clientNode, bool emitError)
{
	m_lastError.clear();

	if (ip.isEmpty() || port == 0)
	{
		m_lastError = QStringLiteral("PLC的IP地址或端口无效");
		if (emitError)
			emit sendCommunicateMessage(m_lastError);
		return false;
	}

	ensureSocket();

	if (m_sock->state() != QAbstractSocket::UnconnectedState)
		disconnectPLC();

	m_serverNode = serverNode;
	m_clientNode = clientNode;

	QElapsedTimer elapsed;
	elapsed.start();
	const auto remainingMs = [&elapsed, timeoutMs]() -> int {
		return qMax(1, timeoutMs - int(elapsed.elapsed())); 
	};

	// 1. 建立 TCP 连接
	m_sock->connectToHost(ip, port);
	if (!m_sock->waitForConnected(remainingMs()))
	{
		m_lastError = QStringLiteral("TCP连接PLC失败：%1").arg(m_sock->errorString());
		if (emitError)
			emit sendCommunicateMessage(m_lastError); // 发送通信错误信息
		disconnectPLC();
		return false;
	}
	m_sock->setSocketOption(QAbstractSocket::LowDelayOption, 1);

	// 2. 发送 FINS/TCP 连接请求帧（共 20 字节）
	QByteArray request;
	request.reserve(20);
	request.append("FINS", 4);
	appendU32(request, 12);                      // 长度：命令(4)+错误码(4)+节点(4)
	appendU32(request, FinsTcpCommand_Connect);  // 命令：连接请求
	appendU32(request, 0);                       // 错误码
	appendU32(request, m_clientNode);            // 客户端节点号（0=由PLC自动分配）
	if (m_sock->write(request) != request.size() || !m_sock->waitForBytesWritten(remainingMs()))
	{
		m_lastError = QStringLiteral("发送FINS/TCP连接请求失败：%1").arg(m_sock->errorString());
		if (emitError)
			emit sendCommunicateMessage(m_lastError); // 发送通信错误信息
		disconnectPLC();
		return false;
	}

	// 3. 接收连接应答：先收 16 字节 FINS/TCP 头，再按 Length 字段收剩余内容
	//    应答格式（FINS/TCP header）：
	//    Header(4) + Length(4) + Command(4) + ErrorCode(4)
	//    + 客户端节点号(4) + 服务端(PLC)节点号(4)
	QByteArray response;
	if (!readExact(16, response, remainingMs()))
	{
		m_lastError = QStringLiteral("接收FINS/TCP连接应答失败：%1").arg(m_sock->errorString());
		if (emitError)
			emit sendCommunicateMessage(m_lastError);
		disconnectPLC();
		return false;
	}
	if (response.left(4) != QByteArrayLiteral("FINS"))
	{
		qDebug() << "应答长度:" << response.size()
			<< "内容:" << response.toHex(' ');
		m_lastError = QStringLiteral("FINS/TCP连接应答格式错误（帧头不是FINS）");
		if (emitError)
			emit sendCommunicateMessage(m_lastError);
		disconnectPLC();
		return false;
	}

	const quint32 length = readU32(response.mid(4, 4));
	const quint32 command = readU32(response.mid(8, 4));
	if (command != FinsTcpCommand_ConnectR || length < 8 || length > 1024)
	{
		qDebug() << "应答长度:" << response.size()
			<< "内容:" << response.toHex(' ');
		m_lastError = QStringLiteral("FINS/TCP连接应答格式错误（命令码或长度不对）");
		if (emitError)
			emit sendCommunicateMessage(m_lastError);
		disconnectPLC();
		return false;
	}

	// Length 从命令码开始计算，已收到命令(4)+错误码(4)，继续收剩余部分
	const qint64 bodyLen = qint64(length) - 8;
	if (bodyLen > 0)
	{
		QByteArray body;
		if (!readExact(bodyLen, body, remainingMs()))
		{
			m_lastError = QStringLiteral("接收FINS/TCP连接应答失败：%1").arg(m_sock->errorString());
			if (emitError)
				emit sendCommunicateMessage(m_lastError);
			disconnectPLC();
			return false;
		}
		response.append(body);
	}

	const quint32 errorCode = readU32(response.mid(12, 4));
	if (errorCode != 0)
	{
		m_lastError = QStringLiteral("PLC拒绝连接，错误码：%1").arg(errorCode);
		if (emitError)
			emit sendCommunicateMessage(m_lastError); // 发送通信错误信息 
		disconnectPLC();
		return false;
	}

	// 应答第 16~19 字节：PLC 分配给客户端的 FINS 节点号（请求填 0 时由 PLC 自动分配）
	if (response.size() >= 20)
	{
		const quint32 clientNode = readU32(response.mid(16, 4));
		if (clientNode != 0 && clientNode <= 0xFE)
			m_clientNode = quint8(clientNode);
	}
	// 应答第 20~23 字节：PLC（服务端）自己的 FINS 节点号
	// 后续 FINS 帧的 DA1 必须用它，不能固定为 1（否则读 D 区会失败）
	if (response.size() >= 24)
	{
		const quint32 serverNode = readU32(response.mid(20, 4));
		if (serverNode != 0 && serverNode <= 0xFE)
			m_serverNode = quint8(serverNode);
	}

	return true;
}

void Communication::disconnectPLC()
{
	if (m_sock == nullptr)
		return;

	if (m_sock->state() != QAbstractSocket::UnconnectedState)
	{
		m_sock->disconnectFromHost();
		if (m_sock->state() != QAbstractSocket::UnconnectedState)
			m_sock->waitForDisconnected(1000);
		if (m_sock->state() != QAbstractSocket::UnconnectedState)
			m_sock->abort();
	}
}

bool Communication::isConnected() const
{
	return m_sock != nullptr && m_sock->state() == QAbstractSocket::ConnectedState;
}

QString Communication::lastError() const
{
	return m_lastError;
}

// 实时读取单个地址的值（一个寄存器字）
bool Communication::readValue(FinsArea area, quint16 address, quint16& value, int timeoutMs)
{
	QVector<quint16> values;
	if (!readValues(area, address, 1, values, timeoutMs))
		return false;

	value = values.value(0);
	return true;
}

// 实时读取从 startAddress 开始的 count 个连续地址的值
bool Communication::readValues(FinsArea area, quint16 startAddress, quint16 count,
	QVector<quint16>& values, int timeoutMs)
{
	values.clear();

	// 轮询线程运行期间，界面线程的读写必须排到轮询线程执行，
	// 不能直接操作 socket（QTcpSocket 只能在创建它的线程里用）
	if (m_pollingActive.load() && QThread::currentThread() != this)
	{
		ManualRequest request;
		request.write = false;
		request.area = area;
		request.address = startAddress;
		request.count = count;
		request.timeoutMs = timeoutMs;
		if (!postManualRequest(request))
			return false;
		values = request.readValues;
		return true;
	}

	m_lastError.clear();

	if (!isConnected())
	{
		m_lastError = QStringLiteral("未连接PLC");
		return false;
	}
	if (count == 0 || count > 999)
	{
		m_lastError = QStringLiteral("读取数量必须在1~999之间");
		return false;
	}

	QByteArray finsResponse;
	if (!sendFinsFrame(buildReadFrame(area, startAddress, count), finsResponse, timeoutMs))
		return false;

	// FINS 应答：10 字节头 + 命令码(2) + 结束代码(2) + 数据
	if (finsResponse.size() < 14)
	{
		m_lastError = QStringLiteral("FINS读取应答长度错误");
		return false;
	}
	if (quint8(finsResponse.at(10)) != 0x01 || quint8(finsResponse.at(11)) != 0x01)
	{
		m_lastError = QStringLiteral("FINS读取应答命令码不匹配");
		return false;
	}

	const quint16 endCode = (quint16(quint8(finsResponse.at(12))) << 8) | quint8(finsResponse.at(13));
	if (endCode != 0)
	{
		m_lastError = QStringLiteral("FINS读取失败，结束代码：0x%1").arg(endCode, 4, 16, QChar('0'));
		return false;
	}

	if (finsResponse.size() < 14 + int(count) * 2)
	{
		m_lastError = QStringLiteral("FINS读取应答数据不完整");
		return false;
	}

	values.reserve(count);
	for (int i = 0; i < count; ++i)
	{
		const int offset = 14 + i * 2;
		const quint16 word = (quint16(quint8(finsResponse.at(offset))) << 8)
			| quint8(finsResponse.at(offset + 1));
		values.append(word);
	}
	return true;
}

// 写入单个寄存器
bool Communication::writeValue(FinsArea area, quint16 address, quint16 value, int timeoutMs)
{
	QVector<quint16> values;
	values.append(value);
	return writeValues(area, address, values, timeoutMs);
}

// 写入从 startAddress 开始的多个连续寄存器
bool Communication::writeValues(FinsArea area, quint16 startAddress,
	const QVector<quint16>& values, int timeoutMs)
{ 
	// 轮询线程运行期间，界面线程的读写必须排到轮询线程执行，
	// 不能直接操作 socket（QTcpSocket 只能在创建它的线程里用）
	if (m_pollingActive.load() && QThread::currentThread() != this)
	{
		ManualRequest request;
		request.write = true;
		request.area = area;
		request.address = startAddress;
		request.count = quint16(values.size());
		request.values = values;
		request.timeoutMs = timeoutMs;
		return postManualRequest(request);
	}

	m_lastError.clear();

	if (!isConnected())
	{
		m_lastError = QStringLiteral("未连接PLC");
		return false;
	}
	if (values.isEmpty() || values.size() > 999)
	{
		m_lastError = QStringLiteral("写入数量必须在1~999之间");
		return false;
	}

	QByteArray finsResponse;
	if (!sendFinsFrame(buildWriteFrame(area, startAddress, values), finsResponse, timeoutMs))
		return false;

	// FINS 应答：10 字节头 + 命令码(2) + 结束代码(2)
	if (finsResponse.size() < 14)
	{
		m_lastError = QStringLiteral("FINS写入应答长度错误");
		return false;
	}
	if (quint8(finsResponse.at(10)) != 0x01 || quint8(finsResponse.at(11)) != 0x02)
	{
		m_lastError = QStringLiteral("FINS写入应答命令码不匹配");
		return false;
	}

	const quint16 endCode = (quint16(quint8(finsResponse.at(12))) << 8) | quint8(finsResponse.at(13));
	if (endCode != 0)
	{
		m_lastError = QStringLiteral("FINS写入失败，结束代码：0x%1").arg(endCode, 4, 16, QChar('0'));
		return false;
	}
	return true;
}

// 写入单个实数（REAL，占连续2个字，低字在前）
bool Communication::writeReal(FinsArea area, quint16 address, float value, int timeoutMs)
{
	quint32 raw = 0;
	memcpy(&raw, &value, sizeof(raw));  // 取 IEEE754 位模式

	QVector<quint16> words;
	words.append(quint16(raw & 0xFFFF));          // 低字
	words.append(quint16((raw >> 16) & 0xFFFF));  // 高字
	return writeValues(area, address, words, timeoutMs);
}

// 读取单个实数（REAL，占连续2个字，低字在前）
bool Communication::readReal(FinsArea area, quint16 address, float& value, int timeoutMs)
{
	QVector<quint16> words;
	if (!readValues(area, address, 2, words, timeoutMs))
		return false;

	const quint32 raw = quint32(words.at(0)) | (quint32(words.at(1)) << 16);
	memcpy(&value, &raw, sizeof(value));
	return true;
}

// 组装存储区读取指令帧（FINS 命令 0101）
QByteArray Communication::buildReadFrame(FinsArea area, quint16 startAddress, quint16 count)
{
	QByteArray frame;
	frame.reserve(18);

	// FINS 指令头（10 字节）
	frame.append(char(0x80));          // ICF：需要应答
	frame.append(char(0x00));          // RSV：保留
	frame.append(char(0x02));          // GCT：网关计数
	frame.append(char(0x00));          // DNA：目标网络号（本机网络）
	frame.append(char(m_serverNode));  // DA1：目标节点号（PLC）
	frame.append(char(0x00));          // DA2：目标单元号（CPU单元）
	frame.append(char(0x00));          // SNA：源网络号
	frame.append(char(m_clientNode));  // SA1：源节点号（本机）
	frame.append(char(0x00));          // SA2：源单元号
	frame.append(char(++m_sid));       // SID：序列号

	// 命令码：0101 = 存储区读取
	frame.append(char(0x01));
	frame.append(char(0x01));
	frame.append(char(quint8(area)));  // 存储区代码
	frame.append(char((startAddress >> 8) & 0xFF));  // 起始地址：字地址高字节
	frame.append(char(startAddress & 0xFF));         // 起始地址：字地址低字节
	frame.append(char(0x00));                        // 位号：字访问固定 0x00
	appendU16(frame, count);           // 读取数量（二进制大端）
	return frame;
}

// 组装存储区写入指令帧（FINS 命令 0102）
QByteArray Communication::buildWriteFrame(FinsArea area, quint16 startAddress, const QVector<quint16>& values)
{
	QByteArray frame;
	frame.reserve(18 + values.size() * 2);

	// FINS 指令头（10 字节）
	frame.append(char(0x80));          // ICF：需要应答
	frame.append(char(0x00));          // RSV：保留
	frame.append(char(0x02));          // GCT：网关计数
	frame.append(char(0x00));          // DNA：目标网络号（本机网络）
	frame.append(char(m_serverNode));  // DA1：目标节点号（PLC）
	frame.append(char(0x00));          // DA2：目标单元号（CPU单元）
	frame.append(char(0x00));          // SNA：源网络号
	frame.append(char(m_clientNode));  // SA1：源节点号（本机）
	frame.append(char(0x00));          // SA2：源单元号
	frame.append(char(++m_sid));       // SID：序列号

	// 命令码：0102 = 存储区写入
	frame.append(char(0x01));
	frame.append(char(0x02));
	frame.append(char(quint8(area)));  // 存储区代码
	frame.append(char((startAddress >> 8) & 0xFF));  // 起始地址：字地址高字节
	frame.append(char(startAddress & 0xFF));         // 起始地址：字地址低字节
	frame.append(char(0x00));                        // 位号：字访问固定 0x00
	appendU16(frame, quint16(values.size())); // 写入数量（二进制大端）
	for (quint16 value : values)
		appendU16(frame, value);              // 数据区：每字2字节大端
	return frame;
}

// 发送 FINS 指令帧并接收应答（finsResponse 为去掉 FINS/TCP 头后的 FINS 应答帧）
bool Communication::sendFinsFrame(const QByteArray& finsFrame, QByteArray& finsResponse, int timeoutMs)
{
	finsResponse.clear();

	if (!isConnected())
	{
		m_lastError = QStringLiteral("未连接PLC");
		return false;
	}

	// 发请求前丢掉上一请求残留的字节，避免应答整体错一位
	if (m_sock->bytesAvailable() > 0)
		m_sock->readAll();

	// FINS/TCP 帧头（16 字节）+ FINS 指令帧
	QByteArray pack;
	pack.reserve(16 + finsFrame.size());
	pack.append("FINS", 4);
	appendU32(pack, quint32(8 + finsFrame.size()));  // 长度：命令(4)+错误码(4)+FINS帧
	appendU32(pack, FinsTcpCommand_FinsFrame);       // 命令：FINS帧发送
	appendU32(pack, 0);                              // 错误码
	pack.append(finsFrame);

	if (m_sock->write(pack) != pack.size() || !m_sock->waitForBytesWritten(timeoutMs))
	{
		m_lastError = QStringLiteral("发送FINS指令失败：%1").arg(m_sock->errorString());
		m_sock->abort();   // 失败即断链，交给 run() 重连，避免半包污染后续帧
		return false;
	}

	// 接收 16 字节 FINS/TCP 应答头
	QByteArray head;
	if (!readExact(16, head, timeoutMs))
	{
		m_lastError = QStringLiteral("接收FINS应答超时");
		m_sock->abort();
		return false;
	}
	if (head.left(4) != QByteArrayLiteral("FINS"))
	{
		m_lastError = QStringLiteral("FINS应答头错误");
		m_sock->abort();
		return false;
	}
	if (readU32(head.mid(8, 4)) != FinsTcpCommand_FinsFrame)
	{
		m_lastError = QStringLiteral("FINS应答命令码错误");
		m_sock->abort();
		return false;
	}

	const quint32 tcpError = readU32(head.mid(12, 4));
	if (tcpError != 0)
	{
		m_lastError = QStringLiteral("FINS/TCP错误码：%1").arg(tcpError);
		if (m_sock->bytesAvailable() > 0)
			m_sock->readAll();
		return false;
	}

	const quint32 length = readU32(head.mid(4, 4));
	if (length < quint32(8) || length > quint32(4096))
	{
		m_lastError = QStringLiteral("FINS应答长度错误");
		m_sock->abort();
		return false;
	}

	// 长度减去命令(4)和错误码(4)即为 FINS 应答帧长度
	const qint64 finsLen = qint64(length) - 8;
	if (finsLen > 0 && !readExact(finsLen, finsResponse, timeoutMs))
	{
		m_lastError = QStringLiteral("接收FINS应答数据超时");
		m_sock->abort();
		return false;
	}

	// 校验 SID（FINS 头第 10 字节），避免把迟到/残留应答当成本次结果
	if (finsResponse.size() > 9 && quint8(finsResponse.at(9)) != m_sid)
	{
		m_lastError = QStringLiteral("FINS应答SID不匹配（期望%1，实际%2）")
			.arg(int(m_sid))
			.arg(int(quint8(finsResponse.at(9))));
		return false;
	}
	return true;
}

// 从 socket 精确读取指定字节数
bool Communication::readExact(qint64 bytesNeeded, QByteArray& out, int timeoutMs)
{
	out.clear();
	if (bytesNeeded <= 0)
		return true;

	QElapsedTimer elapsed;
	elapsed.start();
	while (out.size() < bytesNeeded)
	{
		const qint64 missing = bytesNeeded - out.size();
		if (m_sock->bytesAvailable() < missing)
		{
			const int remaining = timeoutMs - int(elapsed.elapsed());
			if (remaining <= 0 || !m_sock->waitForReadyRead(remaining))
				return false;
		}
		const QByteArray chunk = m_sock->read(missing);
		if (chunk.isEmpty())
		{
			if (m_sock->state() != QAbstractSocket::ConnectedState)
				return false;
			continue;
		}
		out.append(chunk);
	}
	return true;
}
void Communication::getWriteCommunicateData(quint16 startAddress, quint16 count, QVector<quint16>& values)
{
	w_startAddress = startAddress;
	w_count = count;
	w_values = values;  
}
void Communication::getConnectInfo(const QString& ip, quint16 port)
{
	m_ip = ip;
	m_port = port;
}

// ==================== 实时轮询接口 ====================
void Communication::startPlcPolling(const QString& ip, quint16 port, int intervalMs)
{
	// 已在轮询：同一地址直接忽略；地址变了则先停掉旧线程再重启，
	// 否则用户改了 IP 再点“连接PLC”会一直用旧地址重试，表现为一直连不上
	if (isRunning())
	{
		if (m_ip == ip && m_port == port)
			return;
		stopPlcPolling();
	}

	m_ip = ip;
	m_port = port;
	m_intervalMs = qBound(20, intervalMs, 5000);
	m_lastError.clear();

	// 先置位，避免界面线程在 run() 刚启动时直接去操作 socket
	m_pollingActive = true;
	start();                          // run() 里完成连接 + 读写 + 重连
}

void Communication::stopPlcPolling()
{
	if (!isRunning())
		return;

	requestInterruption();
	if (!wait(3000))
	{
		if (m_sock != nullptr)
			m_sock->abort();          // 卡在 waitFor 上时强断，让 run() 尽快退出
		wait(1000);
	}
}

// 界面线程调用：把手动读/写请求交给轮询线程，并等待结果
bool Communication::postManualRequest(ManualRequest& request)
{
	QMutexLocker locker(&m_manualMutex);

	if (!m_pollingActive.load() || !isRunning())
	{
		request.error = QStringLiteral("PLC实时轮询未运行");
		return false;
	}
	if (m_pendingManual != nullptr)
	{
		request.error = QStringLiteral("PLC实时轮询线程正忙，请稍后再试");
		return false;
	}

	m_pendingManual = &request;
	m_manualCond.wakeAll();

	QElapsedTimer timer;
	timer.start();
	// 轮询线程可能正卡在一次 socket 超时或重连退避里，等待时间给足
	const int waitMs = request.timeoutMs + 5000;
	while (!request.done)
	{
		const int remaining = waitMs - int(timer.elapsed());
		if (remaining <= 0)
		{
			if (m_pendingManual == &request)
				m_pendingManual = nullptr;
			request.error = QStringLiteral("等待PLC轮询线程执行读写超时");
			return false;
		}
		m_manualCond.wait(&m_manualMutex, remaining);
	}

	return request.ok;
}

// 轮询线程调用：执行排队的手动读/写
void Communication::processPendingManualRequest()
{
	ManualRequest* request = nullptr;
	{
		QMutexLocker locker(&m_manualMutex);
		request = m_pendingManual;
		m_pendingManual = nullptr;
	}
	if (request == nullptr)
		return;

	bool ok = false;
	if (request->write)
		ok = writeValues(request->area, request->address, request->values, request->timeoutMs);
	else
		ok = readValues(request->area, request->address, request->count, request->readValues, request->timeoutMs);

	const QString operation = request->write ? QStringLiteral("写入") : QStringLiteral("读取");
	if (ok)
		emit sendCommunicateMessage(QStringLiteral("PLC手动%1成功").arg(operation));
	else
		emit sendCommunicateMessage(QStringLiteral("PLC手动%1失败：%2").arg(operation, m_lastError));

	QMutexLocker locker(&m_manualMutex);
	request->ok = ok;
	request->error = m_lastError;
	request->done = true;
	m_manualCond.wakeAll();
}

// 轮询线程退出时，唤醒还在等待的手动请求，避免界面线程一直卡住
void Communication::failPendingManualRequest(const QString& reason)
{
	QMutexLocker locker(&m_manualMutex);
	if (m_pendingManual != nullptr)
	{
		m_pendingManual->ok = false;
		m_pendingManual->error = reason;
		m_pendingManual->done = true;
		m_pendingManual = nullptr;
		m_manualCond.wakeAll();
	}
}

void Communication::setPublishCommands(const PlcCommands& cmd)
{
	QMutexLocker lock(&m_dataMutex);
	m_commands = cmd;
}

void Communication::setCamera1Command(float startValue, float resultValue)
{
	QMutexLocker lock(&m_dataMutex);
	m_commands.cam1Start = startValue;
	m_commands.cam1Result = resultValue;
}

void Communication::setCamera2Command(float startValue, float resultValue)
{
	QMutexLocker lock(&m_dataMutex);
	m_commands.cam2Start = startValue;
	m_commands.cam2Result = resultValue;
}

void Communication::setCamera1Result(float resultValue)
{
	QMutexLocker lock(&m_dataMutex);
	m_commands.cam1Result = resultValue;
}

void Communication::setCamera2Result(float resultValue)
{
	QMutexLocker lock(&m_dataMutex);
	m_commands.cam2Result = resultValue;
}

void Communication::clearCamera1Result()
{
	QMutexLocker lock(&m_dataMutex);
	m_commands.cam1Result = 0.0f;
}

void Communication::clearCamera2Result()
{
	QMutexLocker lock(&m_dataMutex);
	m_commands.cam2Result = 0.0f;
}

Communication::PlcSignals Communication::lastSignals() const
{
	QMutexLocker lock(&m_dataMutex);
	return m_signals;
}

void Communication::ensureSocket()
{
	// socket 只能在"使用它的线程"里，否则 waitForReadyRead/write 都会失败
	if (m_sock != nullptr && m_sock->thread() != QThread::currentThread())
	{
		m_sock->abort();
		m_sock->moveToThread(QThread::currentThread());
	}
	if (m_sock == nullptr)
		m_sock = new QTcpSocket();    // 不设 parent，才能 moveToThread
}

// ==================== 批量读/写 REAL 与 String ====================
bool Communication::readReals(FinsArea area, quint16 startAddress, int count,
	QVector<float>& values, int timeoutMs)
{
	values.clear();
	if (count <= 0 || count > 480)
	{
		m_lastError = QStringLiteral("实数个数必须在1~480之间");
		return false;
	}

	QVector<quint16> words;
	if (!readValues(area, startAddress, quint16(count * 2), words, timeoutMs))
		return false;
	if (words.size() < count * 2)
	{
		m_lastError = QStringLiteral("实数应答数据不完整");
		return false;
	}

	values.reserve(count);
	for (int i = 0; i < count; ++i)
		values.append(wordsToReal(words.at(i * 2), words.at(i * 2 + 1)));
	return true;
}

bool Communication::writeReals(FinsArea area, quint16 startAddress,
	const QVector<float>& values, int timeoutMs)
{
	if (values.isEmpty() || values.size() > 480)
	{
		m_lastError = QStringLiteral("实数个数必须在1~480之间");
		return false;
	}

	QVector<quint16> words;
	words.reserve(values.size() * 2);
	for (float value : values)
	{
		words.append(realLowWord(value));    // 低字在前
		words.append(realHighWord(value));
	}
	return writeValues(area, startAddress, words, timeoutMs);
}

bool Communication::readString(FinsArea area, quint16 startAddress, int wordCount,
	QString& text, int timeoutMs)
{
	text.clear();
	if (wordCount <= 0 || wordCount > 480)
	{
		m_lastError = QStringLiteral("字符串长度必须在1~480字之间");
		return false;
	}

	QVector<quint16> words;
	if (!readValues(area, startAddress, quint16(wordCount), words, timeoutMs))
		return false;

	// 欧姆龙 DM 里的 String：每字 2 个 ASCII 字符，高字节在前，遇 0x00 结束
	QByteArray raw;
	raw.reserve(words.size() * 2);
	for (quint16 word : words)
	{
		raw.append(char((word >> 8) & 0xFF));
		raw.append(char(word & 0xFF));
	}
	const int nul = raw.indexOf('\0');
	if (nul >= 0)
		raw.truncate(nul);
	while (!raw.isEmpty() && (raw.at(raw.size() - 1) == '\xFF' || raw.at(raw.size() - 1) == ' '))
		raw.chop(1);

	text = QString::fromLatin1(raw).trimmed();
	return true;
}

