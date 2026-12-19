#include "PolePieceMeasureWin.h"
#include <algorithm>
void PolePieceMeasureWin::on_btnLoadCloud_clicked()
{	
	
	// 打开文件选择对话框，支持的格式为PLY和PCD
	QString fileName = QFileDialog::getOpenFileName(this, tr("Open Point Cloud File"), "", tr("Point Cloud Files (*.ply *.pcd)"));

	// 如果未选择文件，则返回
	if (fileName.isEmpty()) {
		return;
	}

	// 获取文件扩展名，以区分文件格式
	QFileInfo fileInfo(fileName);
	QString ext = fileInfo.suffix().toLower();

	Init_Clear();
	source_cloud.reset(new pcl::PointCloud<pcl::PointXYZ>);
	source_cloud->clear(); 
	separate_clouds.clear();
	m_Spot_Check_Cloud_A.reset(new pcl::PointCloud<pcl::PointXYZ>);
	m_Spot_Check_Cloud_A->clear();  
	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
	ui->Single_A_PointShow->setPointCloud(cloud);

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
	source_cloud = cloud;
	source_cloud_raw = source_cloud;   // 保存未裁剪的原始点云，供重复识别时重新裁剪

	//source_cloud->width= source_cloud->size();
	//source_cloud->height= 1;
	//source_cloud->is_dense  =true;
	//roi_cloud = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
	roi_cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
	roiPercent = InfoSuanFa.editRoiPercent.toDouble();
	centerPercent = InfoSuanFa.editCentrePoint_A.toDouble();
	//roi_cloud = roiAcquire(source_cloud, roiPercent, centerPercent);//划定一个ROI范围
	roi_cloud = slash_line_deal_A(source_cloud, roiPercent, centerPercent);
	ui->tableFrame->clearContents();    // 清空单元格内容，表头不变
	ui->tableFrame->setRowCount(0);    // 设置为0行，彻底清空内容，表头依然会显示
	if (ui->checkbox_roi->isChecked())
	{
		ui->openGLWidget_Result->showPointCloud(roi_cloud);
 	}
	else
	{
 		ui->openGLWidget_Result->showPointCloud(source_cloud);
	}
	source_separate_clouds.clear();
	source_separate_clouds = separateCloud(source_cloud);
	ParamUi->editPointCloudFramNum->setText(QString::number(source_separate_clouds.size()));
	if (ui->checkBox_auto->isChecked())
	{
		on_btndebug_A_clicked();
	}

	 
 }
void  PolePieceMeasureWin::onslotReceiveCloud()
{
	if (m_isClosing.load(std::memory_order_relaxed))
	{
		return;
	}
	onbtnStopCollectPointClicked();
	Init_Clear();
	source_cloud.reset(new pcl::PointCloud<pcl::PointXYZ>);
	source_cloud->clear(); separate_clouds.clear();
	source_separate_clouds.clear(); 
	source_cloud = _callOneTimes->cloudsResultDeal;

	if(dianjian_A)
	{
		dianjian_A = false;
		on_btnCheck_Spot_A_clicked();
		on_btnCheck_Spot_Recongize_A_clicked();
		plc->setCamera1Result(10.0f);
		return;
 	}
	 
	source_cloud_raw = source_cloud;   // 保存未裁剪的原始点云，供重复识别时重新裁剪
 	separate_clouds = separateCloud(source_cloud);
	source_separate_clouds = separateCloud(source_cloud);
	ParamUi->editPointCloudFramNum->setText(QString::number(source_separate_clouds.size())); 
	roi_cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
	roi_cloud->clear();
	 /*****************************************************************/
 
	 
 	roiPercent = InfoSuanFa.editRoiPercent.toDouble();
	centerPercent = InfoSuanFa.editCentrePoint_A.toDouble();
 	roi_cloud = slash_line_deal_A(source_cloud, roiPercent, centerPercent);
	ui->tableFrame->clearContents();    // 清空单元格内容，表头不变
	ui->tableFrame->setRowCount(0);    // 设置为0行，彻底清空内容，表头依然会显示
	if (ui->checkbox_roi->isChecked())
	{
		ui->openGLWidget_Result->showPointCloud(roi_cloud);
	}
	else
	{
		ui->openGLWidget_Result->showPointCloud(source_cloud);
	}
 
	if (ui->checkBox_auto->isChecked())
	{
		on_btndebug_A_clicked();
	} 

	/***************************************************/
	//ui->tableFrame->clearContents();    // 清空单元格内容，表头不变
	//ui->tableFrame->setRowCount(0);    // 设置为0行，彻底清空内容，表头依然会显示
	////updateViewer(source_cloud);
	//if (ui->checkBox_auto->isChecked())
	//{
	//	on_btndebug_A_clicked();
	//}
}

void PolePieceMeasureWin::on_btndebug_A_clicked()//debug
{	
	if (!source_cloud||source_cloud->points.empty())
	{
		QMessageBox::warning(this, QStringLiteral("Warning"), QStringLiteral("请加载点云A"));
		return;
	}
	iniSettingParam();
	roiPercent = InfoSuanFa.editRoiPercent.toDouble();
	centerPercent = InfoSuanFa.editCentrePoint_A.toDouble();
	auto sepToSingleCloud = separateCloud(source_cloud_raw && !source_cloud_raw->points.empty() ? source_cloud_raw : source_cloud);
	//source_cloud=pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
	int NumSourceCloud = static_cast<int>(sepToSingleCloud.size());
	int startfram = ParamUi->editPointStartFram->text().toInt();
	source_cloud = mergeRange(sepToSingleCloud, startfram, startfram+ ParamUi->editCheckThreshold->text().toInt() - 1);
	source_separate_clouds = separateCloud(source_cloud);   // 与裁剪后的点云保持一致，避免表格ID错位

	for (int i = 0; i < 10; i++)
	{ 
		RightMostIndex = false;
		LeftMostIndex = false;
		
		roi_cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
		roi_cloud.reset();
 		//roi_cloud = roiAcquire(source_cloud, roiPercent, centerPercent);//划定一个ROI范围 
 		roi_cloud = slash_line_deal_A(source_cloud, roiPercent, centerPercent);
		if (!roi_cloud || roi_cloud->empty())
		{
			// 划线失败（没有可用的点云帧）：清空识别数据，避免空点云继续参与识别
			Init_Clear();
			break;
		}

		auto sep_roi= separateCloud(roi_cloud);
		int N = static_cast<int>(sep_roi.size());
		//roi_cloud_Roi = mergeRange(sep_roi, 0, N - ParamUi->editCheckThreshold->text().toInt() - 1);
		bool result = StartRecongize(roi_cloud);//改成void类型		 
		if (RightMostIndex)
		{
 			centerPercent = centerPercent + 2.5;
 		}		
		if (LeftMostIndex)
		{
 			centerPercent = centerPercent - 1.5;
		}
		if(!RightMostIndex && !LeftMostIndex)
		{
			break;
		}
	}
	//if (Calucate_Width_Depth.m_width.size()<80)
	//{
	//	ui->Result_A->setText("NG");
	//	ui->Result_A->setStyleSheet("color: rgb(255,0,0);");          // ��ɫ 
	//	return;
	//}
	if (_multifyRecognize.empty() || ID_SELECT.empty() || separate_clouds.empty()||
		_multifyRecognize.size() <= InfoSuanFa.editPointStartFramNumSlade.toInt() * 2 / 3)
	{
		ui->Result_A->setText(QStringLiteral("NG"));
		ui->Result_A->setStyleSheet(QStringLiteral("color: rgb(255,0,0);"));
		RecordData(QStringLiteral("A识别失败：未找到有效肩点"), 2);
		_callOneTimes->class_A_B.State_A = CallOneTimes::SYS_RESULT_FEEDBACK;
		double huancunjuli_A = _callOneTimes->class_A_B.Result_A.Number_CameraHuanCunDis;
		double huancunjuli_B = _callOneTimes->class_A_B.Result_B.Number_CameraHuanCunDis;
		send2DVisionCommand(QStringLiteral("3D1,RESULT,%1,%2,%3,NGend").arg(_callOneTimes->class_A_B.Result_A.Number_CameraCaptures).arg(huancunjuli_A).arg(huancunjuli_B));
		plc->setCamera1Result(11.0f); 
		Show_CurrentAB_Table_Show_Empty_A();
 		return;
	}
	Result_A_Show();
	new_A_updateTable(); tableAB_Show();
	ShowThreeVectorPoint(ThreePointToRGBcloud(_multifyRecognize));
	Show_CurrentAB_Table_Show();
	//exportToCSV();
	//on_btnTestShow_clicked();
  }
#pragma region 点检分离后的点云
pcl::PointCloud<pcl::PointXYZ>::Ptr PolePieceMeasureWin::Seperate_Spot_Check_Cloud_A(pcl::PointCloud<pcl::PointXYZ>::Ptr sr_cloud, int index)//点检分离后的点云
{
	auto  sep_cloud = separateCloud(sr_cloud); 
	int N = static_cast<int>(sep_cloud.size()); 
	auto merged_cloud = mergeRange(sep_cloud, N-index, N-1);
	return merged_cloud;
}
pcl::PointCloud<pcl::PointXYZ>::Ptr PolePieceMeasureWin::mergeRange(const std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>& sep_cloud,
	int min_index, int max_index)
{
	pcl::PointCloud<pcl::PointXYZ>::Ptr merged(
		new pcl::PointCloud<pcl::PointXYZ>);

	// 1) 空输入
	if (sep_cloud.empty()) {
		merged->width = 0;
		merged->height = 0;
		return merged;
	}

	// 2) 保证 min <= max，交换一下
	if (min_index > max_index)
		std::swap(min_index, max_index);

	// 3) clamp 到 [0, size-1]
	const int N = static_cast<int>(sep_cloud.size());
	const int lo = std::max(min_index, 0);
	const int hi = std::min(max_index, N - 1);

	// 4) 区间无效（例如 min 越过了尾部）
	if (lo > hi) {
		merged->width = 0;
		merged->height = 0;
		return merged;
	}

	// 5) 先算总点数，一次 reserve
	size_t total = 0;
	for (int i = lo; i <= hi; ++i)
		if (sep_cloud[i]) total += sep_cloud[i]->size();
	merged->points.reserve(total);

	// 6) 依次追加
	for (int i = lo; i <= hi; ++i) {
		if (!sep_cloud[i] || sep_cloud[i]->empty()) continue;
		merged->points.insert(merged->points.end(),
			sep_cloud[i]->points.begin(),
			sep_cloud[i]->points.end());
	}

	merged->width = merged->points.size();
	merged->height = 1;
	merged->is_dense = true;
	return merged;
}
#pragma endregion
//先分离出单帧 使用一个容器存放单帧点云  首帧点云为基础  后面的每一条点云递减或者递增，递减或者递增多少的roiPercent计算出来，但是不能太长，只能用前几帧
pcl::PointCloud<pcl::PointXYZ>::Ptr PolePieceMeasureWin::roiAcquire(pcl::PointCloud<pcl::PointXYZ>::Ptr  sourcecloud, double roiPercent, double centerPercent)
{
	// 相对宽度百分比 roiPercent
	//roiPercent = InfoSuanFa.editRoiPercent.toDouble(); //ui->editROI->text().toDouble();
	roiPercent = std::max(1.0, std::min(roiPercent, 100.0)); // 限制1~100

	// 中心位置百分比 centerPercent
   // centerPercent = InfoSuanFa.editCentrePoint.toDouble(); // ui->editROI_2->text().toDouble();
	centerPercent = std::max(0.0, std::min(centerPercent, 100.0)); // 限制0~100
	pcl::PointCloud<pcl::PointXYZ>::Ptr source_clouds(new pcl::PointCloud<pcl::PointXYZ>);

	if (!sourcecloud->empty())
	{
		double xMin = std::numeric_limits<double>::max();
		double xMax = -std::numeric_limits<double>::max();
		for (const auto& pt : sourcecloud->points) {
			xMin = std::min(xMin, static_cast<double>(pt.x));
			xMax = std::max(xMax, static_cast<double>(pt.x));
		}

		double xRange = xMax - xMin;
		double roiRatio = roiPercent / 100.0;
		double centerRatio = centerPercent / 100.0;

		double roiWidth = roiRatio * xRange;
		double roiCenter = xMin + centerRatio * xRange;

		// 计算ROI起点和终点
		double roiStart = roiCenter - roiWidth / 2.0;
		double roiEnd = roiCenter + roiWidth / 2.0;
 		//过滤符合条件的点
		for (const auto& pt : sourcecloud->points) {
			if (pt.x >= roiStart && pt.x <= roiEnd) {
				source_clouds->points.push_back(pt);
			}
		} 
	}
	return source_clouds;
}

std::vector< pcl::PointCloud<pcl::PointXYZ>::Ptr> PolePieceMeasureWin::NineJie(pcl::PointCloud<pcl::PointXYZ>::Ptr  roiCloud)
{
	//点云长度
	size_t point_length = roiCloud->size();
	size_t point_3_length = 0;
	//判断point_length是否为3的倍数
	point_3_length = point_length % 3;
	if (point_3_length!=0)
	{
		point_length = point_length - point_3_length;
	}
	else
	{
		point_length = point_length;
	}
	std::vector< pcl::PointCloud<pcl::PointXYZ>::Ptr> sanJie_Cloud; //sanJie_Cloud.resize(3);
	// 假设 roiCloud 已经填充好;roiCloud->points[i].x 单调递增。
	std::sort(roiCloud->points.begin(),
		roiCloud->points.end(),
		[](const pcl::PointXYZ& a, const pcl::PointXYZ& b)
		{
			return a.x < b.x;   // 按 x 从小到大
		});
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_first(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_second(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_third(new pcl::PointCloud<pcl::PointXYZ>);
	/*pcl::PointCloud<pcl::PointXYZ>::Ptr leng_fourth(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_five(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_six(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_seven(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_eight(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_nine(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_first1(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_second1(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_third1(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_fourth1(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_five1(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_six1(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_seven1(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_eight1(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr leng_nine1(new pcl::PointCloud<pcl::PointXYZ>);*/
	leng_first->resize(point_length / 3);
	leng_first->width = point_length / 3;
	leng_first->height =1;
	leng_first->is_dense =true;
	
	leng_second->resize(point_length / 3);
	leng_second->width = point_length / 3;
	leng_second->height =1;
	leng_second->is_dense =true;
	
	leng_third->resize(point_3_length+point_length / 3 );
	leng_third->width = point_length / 3 +point_3_length;
	leng_third->height =1;
	leng_third->is_dense =true;
	
	//leng_fourth->resize(point_length / 18);
	//leng_fourth->width = point_length / 18;
	//leng_fourth->height =1;
	//leng_fourth->is_dense =true;
	//
	//leng_five->resize(point_length / 18);
	//leng_five->width = point_length / 18;
	//leng_five->height =1;
	//leng_five->is_dense =true;
	//
	//leng_six->resize(point_length / 18 );
	//leng_six->width = point_length / 18;// +point_3_length;
	//leng_six->height =1;
	//leng_six->is_dense =true;
	//
	//leng_seven->resize(point_length / 18);
	//leng_seven->width = point_length / 18;
	//leng_seven->height =1;
	//leng_seven->is_dense =true;
	//
	//leng_first1->resize(point_length / 18);
	//leng_first1->width = point_length / 18;
	//leng_first1->height =1;
	//leng_first1->is_dense =true;
	//
	//leng_second1->resize(point_length / 18);
	//leng_second1->width = point_length / 18;
	//leng_second1->height =1;
	//leng_second1->is_dense =true;
	//
	//leng_third1->resize(point_length / 18 );
	//leng_third1->width = point_length / 18;// +point_3_length;
	//leng_third1->height =1;
	//leng_third1->is_dense =true;
	//
	//leng_fourth1->resize(point_length / 18);
	//leng_fourth1->width = point_length / 18;
	//leng_fourth1->height =1;
	//leng_fourth1->is_dense =true;
	//
	//leng_five1->resize(point_length / 18);
	//leng_five1->width = point_length / 18;
	//leng_five1->height =1;
	//leng_five1->is_dense =true;
	//
	//leng_six1->resize(point_length / 18 );
	//leng_six1->width = point_length / 18;// +point_3_length;
	//leng_six1->height =1;
	//leng_six1->is_dense =true;
	//
	//leng_seven1->resize(point_length / 18);
	//leng_seven1->width = point_length / 18;
	//leng_seven1->height =1;
	//leng_seven1->is_dense =true;
	//
	//leng_eight1->resize(point_length / 18);
	//leng_eight1->width = point_length / 18;
	//leng_eight1->height =1;
	//leng_eight1->is_dense =true;
	//
	//leng_nine1->resize(point_length / 18 );
	//leng_nine1->width = point_length / 18;// +point_3_length;
	//leng_nine1->height =1;
	//leng_nine1->is_dense =true;

	for (size_t i = 0; i < point_length/3 ;++i)
	{
		leng_first->points[i] = roiCloud->points[i];
	}
	for (size_t i = point_length / 3; i < 2*point_length/3 ;++i)
	{
		leng_second->points[i- point_length / 3] = roiCloud->points[i];
	}

	for (size_t i =2 * point_length / 3; i <point_length+ point_3_length;++i)
	//for (size_t k =2 * point_length / 18; k < point_length+ point_3_length;++k)
	{
		leng_third->points[i - 2 * point_length / 3] = roiCloud->points[i];
	}
	
	//for (size_t i = 3 * point_length / 18; i < 4*point_length/18 ;++i)
	//{
	//	leng_first->points[i- 3 * point_length / 18] = roiCloud->points[i];
	//}
	//for (size_t i = 4 * point_length / 18; i < 5*point_length/18 ;++i)
	//{
	//	leng_second->points[i- 4*point_length / 18] = roiCloud->points[i];
	//}

	//for (size_t i =5 * point_length / 18; i < 6*point_length/18;++i)
	////for (size_t k =2 * point_length / 18; k < point_length+ point_3_length;++k)
	//{
	//	leng_third->points[i - 5 * point_length / 18] = roiCloud->points[i];
	//}
	//for (size_t i = 6 * point_length / 18; i < 7*point_length/18 ;++i)
	//{
	//	leng_first->points[i- 6 * point_length / 18] = roiCloud->points[i];
	//}
	//for (size_t i = 7 * point_length / 18; i < 8*point_length/18 ;++i)
	//{
	//	leng_second->points[i- 7*point_length / 18] = roiCloud->points[i];
	//}

	//for (size_t i =8 * point_length / 18; i < 9*point_length/18+ point_3_length;++i)
	////for (size_t k =2 * point_length / 18; k < point_length+ point_3_length;++k)
	//{
	//	leng_third->points[i - 8 * point_length / 18] = roiCloud->points[i];
	//}

	//for (size_t i = 9 * point_length / 18; i < 10*point_length/18 ;++i)
	//{
	//	leng_first->points[i- 9 * point_length / 18] = roiCloud->points[i];
	//}
	//for (size_t i = 10*point_length / 18; i < 11*point_length/18 ;++i)
	//{
	//	leng_second->points[i- 10*point_length / 18] = roiCloud->points[i];
	//}

	//for (size_t i =11 * point_length / 18; i <12* point_length/18;++i)
	////for (size_t k =2 * point_length / 18; k < point_length+ point_3_length;++k)
	//{
	//	leng_third->points[i - 11 * point_length / 18] = roiCloud->points[i];
	//}
	//
	//for (size_t i = 12 * point_length / 18; i < 13*point_length/18 ;++i)
	//{
	//	leng_first->points[i- 12 * point_length / 18] = roiCloud->points[i];
	//}
	//for (size_t i = 13 * point_length / 18; i < 14*point_length/18 ;++i)
	//{
	//	leng_second->points[i- 13*point_length / 18] = roiCloud->points[i];
	//}

	//for (size_t i =14 * point_length / 18; i < 15*point_length/18;++i)
	////for (size_t k =2 * point_length / 18; k < point_length+ point_3_length;++k)
	//{
	//	leng_third->points[i - 14 * point_length / 18] = roiCloud->points[i];
	//}
	//for (size_t i = 15 * point_length / 18; i < 16*point_length/18 ;++i)
	//{
	//	leng_first->points[i- 15 * point_length / 18] = roiCloud->points[i];
	//}
	//for (size_t i = 16 * point_length / 18; i < 17*point_length/18 ;++i)
	//{
	//	leng_second->points[i- 16*point_length / 18] = roiCloud->points[i];
	//}

	//for (size_t i =17 * point_length / 18; i < 18*point_length/18+ point_3_length;++i)
	////for (size_t k =2 * point_length / 18; k < point_length+ point_3_length;++k)
	//{
	//	leng_third->points[i - 17 * point_length / 18] = roiCloud->points[i];
	//}

	sanJie_Cloud.push_back(leng_first);
	sanJie_Cloud.push_back(leng_second);
	sanJie_Cloud.push_back(leng_third);
	
	/*sanJie_Cloud.push_back(leng_fourth);
	sanJie_Cloud.push_back(leng_five);
	sanJie_Cloud.push_back(leng_six);
	
	sanJie_Cloud.push_back(leng_seven);
	sanJie_Cloud.push_back(leng_eight);
	sanJie_Cloud.push_back(leng_nine);
	
	sanJie_Cloud.push_back(leng_first1);
	sanJie_Cloud.push_back(leng_second1);
	sanJie_Cloud.push_back(leng_third1);
	
	sanJie_Cloud.push_back(leng_fourth1);
	sanJie_Cloud.push_back(leng_five1);
	sanJie_Cloud.push_back(leng_six1);
	
	sanJie_Cloud.push_back(leng_seven1);
	sanJie_Cloud.push_back(leng_eight1);
	sanJie_Cloud.push_back(leng_nine1);*/
	return sanJie_Cloud;
}
//PolePieceMeasureWin::ThreePoint PolePieceMeasureWin::YIJie(pcl::PointCloud<pcl::PointXYZ>::Ptr  yijieCloud, int pinghuaxishu)
//{
//	pcl::PointCloud<pcl::PointXYZ>::Ptr pinghua_cloud = slidingAverageZ(yijieCloud, pinghuaxishu);
//	pinghua_cloud->width = source_cloud->size();
//	pinghua_cloud->height = 1;
//	pinghua_cloud->is_dense = true;
//	nihe_cloud = nihe_Roate(pinghua_cloud);
//	//思路：判断凹槽最低点，然后找到凹槽的肩点；
//	PolePieceMeasureWin::ThreePoint single_threePoint;
//
//	double min_z = std::numeric_limits<double>::max();
//	int min_index = -1;
//	int down_idx = -1;
//
//	// 遍历所有点
//	for (size_t i = 0; i < nihe_cloud->size(); ++i) {
//		if (nihe_cloud->points[i].z < min_z) {
//			min_z = nihe_cloud->points[i].z;
//			min_index = i;
//		}
//	}
//	down_idx = min_index;
//	pcl::PointXYZ down_point;
//	//if ((yijieCloud->points[0].z - yijieCloud->points[down_idx].z) / (yijieCloud->points[0].x - yijieCloud->points[down_idx].x)>-0.005)//-0.084
//	bool ok = false;
//	float didianThreshold = InfoSuanFa.editGaoDuChaThreshold.toFloat(); //ui->editbottom->text().toFloat(&ok);
//	if ((nihe_cloud->points[0].z - nihe_cloud->points[down_idx].z) < didianThreshold)//-0.008
//	{
//		down_point = yijieCloud->points[down_idx];
//		down_point.z = 0;
//	}
//	else
//	{
//		down_point = yijieCloud->points[down_idx];
//		sandian_suoyin.down_index.push_back(down_idx);
//		single_threePoint.downShoulder = down_point;//*************低点***************** 
//	}
//
//	//以最低点位置的索引，向两边扩展，向左找到第一次出现 斜率>=0
//	std::vector<double> left_xielv;
//	size_t left_idx = 0;                 // 默认值 
//	for (size_t i = down_idx; i > 1; --i)
//	{
//		double left_kerial = (nihe_cloud->points[i].z - nihe_cloud->points[i - 1].z) / (nihe_cloud->points[i].x - nihe_cloud->points[i - 1].x);
//		if (left_kerial > 0)
//		{
//			left_idx = i;
//			break;
//		}
//		/*else if(i==0)
//		{
//			left_idx = 0;
//			break;
//
//		}*/
//	}
//	if (down_point.z != 0)
//	{
//		sandian_suoyin.left_index.push_back(left_idx);
//		pcl::PointXYZ left_point = yijieCloud->points[left_idx];//***********左点*******************
//		single_threePoint.leftShoulder = left_point;
//	}
//
//	std::vector<double> right_xielv;
//	size_t right_idx = nihe_cloud->size() - 1;                 // 默认值 
//	for (size_t i = down_idx; i < nihe_cloud->size() - 1; ++i)
//	{
//		double right_kerial = (nihe_cloud->points[i].z - nihe_cloud->points[i + 1].z) / (nihe_cloud->points[i].x - nihe_cloud->points[i + 1].x);
//		if (right_kerial <= 0)
//		{
//			right_idx = i;
//			break;
//		}
//		/*else if(i== nihe_cloud->size() - 1)
//		{
//			right_idx = nihe_cloud->size()-1;
//			break;
//		}*/
//	}
//	if (down_point.z != 0)
//	{
//		sandian_suoyin.right_index.push_back(right_idx);
//		pcl::PointXYZ right_point = yijieCloud->points[right_idx];//***********右点*******************
//		single_threePoint.rightShoulder = right_point;
//	}
//	return single_threePoint;
//}
//
//PolePieceMeasureWin::ThreePoint PolePieceMeasureWin::YIJie(pcl::PointCloud<pcl::PointXYZ>::Ptr  yijieCloud, int pinghuaxishu)
//{
//	pcl::PointCloud<pcl::PointXYZ>::Ptr pinghua_cloud = slidingAverageZ(yijieCloud, pinghuaxishu);
//	pcl::PointCloud<pcl::PointXYZ>::Ptr nihe_cloud(new pcl::PointCloud<pcl::PointXYZ>);
//
//	pinghua_cloud->width = yijieCloud->size();
//	pinghua_cloud->height = 1;
//	pinghua_cloud->is_dense = true;
// 	nihe_cloud = nihe_Roate(pinghua_cloud);
//	//思路：判断凹槽最低点，然后找到凹槽的肩点；
//	PolePieceMeasureWin::ThreePoint single_threePoint; 
//	double min_z = std::numeric_limits<double>::max();
//	int min_index = -1;
//	int down_idx = -1;
//
//
//	//左肩点和右肩点的索引与底点的差值
//	int left_2_bottom = -1;
//	int right_2_bottom = -1;
//	// 遍历所有点
//	for (size_t i = 0; i < nihe_cloud->size(); ++i) {
//		if (nihe_cloud->points[i].z < min_z) {
//			min_z = nihe_cloud->points[i].z;
//			min_index = i;
//		}
//	}
//	down_idx = min_index;
//	pcl::PointXYZ down_point;
//	//if ((yijieCloud->points[0].z - yijieCloud->points[down_idx].z) / (yijieCloud->points[0].x - yijieCloud->points[down_idx].x)>-0.005)//-0.084
//	bool ok = false;
//	float didianThreshold = InfoSuanFa.editGaoDuChaThreshold.toFloat(); //ui->editbottom->text().toFloat(&ok);
//	if ((nihe_cloud->points[0].z - nihe_cloud->points[down_idx].z) < didianThreshold)//-0.008
//	{ 
//		down_point = yijieCloud->points[down_idx];
//		down_point.z = 0;
//	}
//	else
//	{
//		if (down_idx<2)
//		{
//			down_idx = 2;
//		}
//		int max_index = -1;
//		if (down_idx>178)
//		{
//			max_index = 179;
// 		}
//		else
//		{
//			max_index = down_idx + 2;
//		}
//		//加一个二次定位的功能，那就是比较一下前面和后面的点的Z值，找Z值的最小值索引
//		std::vector<double> min_Z;
//		for (int i = down_idx - 2; i < max_index; i++)
//		{
//			min_Z.push_back(yijieCloud->points[i].z);
//		}
//		double z_min = std::numeric_limits<double>::max();
//		int    i_min = -1;                 // 记录最小值对应的下标
//
//		for (int i = down_idx - 2; i < max_index; ++i)
//		{
//			double z = yijieCloud->points[i].z;
//			if (z < z_min)                 // 遇到更小的就更新
//			{
//				z_min = z;
//				down_idx = i;
//			}
//		}
// 		down_point = yijieCloud->points[down_idx];
//		sandian_suoyin.down_index.push_back(down_idx);
//		single_threePoint.downShoulder = down_point;//*************低点***************** 
//	}
//
//	//以最低点位置的索引，向两边扩展，向左找到第一次出现 斜率>=0
//	//修改算法：将从最低点为中心，向两边扩展20个点
//	std::vector<double> left_xielv;
//	int left_idx = 0;                 // 默认值 
//	int bianlijiandianshu = ParamUi->editSlope->text().toInt();
//
//	if (down_idx < bianlijiandianshu)
//	{ 
// 		for (int i = down_idx; i > 1; --i)
//		{
//
//			double left_kerial = (nihe_cloud->points[down_idx].z - nihe_cloud->points[i - 1].z) / (nihe_cloud->points[down_idx].x - nihe_cloud->points[i - 1].x);
//			left_xielv.push_back(left_kerial);
//			/*double leftthreshould = ParamUi->editRadius->text().toDouble();
//		if (left_kerial > leftthreshould)
//		{
//			left_idx = i;
//			break;
//		}*/
//			/*double left_kerial = (nihe_cloud->points[i].z - nihe_cloud->points[i-1].z) / (nihe_cloud->points[i].x - nihe_cloud->points[i-1].x);
//		double leftthreshould = ParamUi->editRadius->text().toDouble();
//		if (left_kerial>leftthreshould)
//		{
//			left_idx = i;
//			break;
//		}*/
//			/*else if(i==0)
//		{
//			left_idx = 0;
//			break;
//
//		}*/
//		}
//     }
//	else
//	{
//		for (int i = down_idx; i > down_idx- bianlijiandianshu; --i)
//		{
//			double left_kerial = (nihe_cloud->points[down_idx].z - nihe_cloud->points[i - 1].z) / (nihe_cloud->points[down_idx].x - nihe_cloud->points[i - 1].x);
//			left_xielv.push_back(left_kerial);
//			/*double left_kerial = (nihe_cloud->points[i].z - nihe_cloud->points[i - 1].z) / (nihe_cloud->points[i].x - nihe_cloud->points[i - 1].x);
//			double leftthreshould = ParamUi->editRadius->text().toDouble();
//			if (left_kerial > leftthreshould)
//			{
//				left_idx = i;
//				break;
//			}*/
//			/*double left_kerial = (nihe_cloud->points[i].z - nihe_cloud->points[i-1].z) / (nihe_cloud->points[i].x - nihe_cloud->points[i-1].x);
//			double leftthreshould = ParamUi->editRadius->text().toDouble();
//			if (left_kerial>leftthreshould)
//			{
//				left_idx = i;
//				break;
//			}*/
//			/*else if(i==0)
//			{
//				left_idx = 0;
//				break;
//
//			}*/
//		}
//	}
//	if (down_point.z != 0)
//	{
//		//把数组里面的最小值找出来
//	// 1. 找最小值迭代器
//		auto it = std::min_element(left_xielv.begin(), left_xielv.end());
//
//		// 2. 最小值
//		double min_val = *it;
//
//		// 3. 对应的序列号（下标）
//		left_idx = down_idx - std::distance(left_xielv.begin(), it);
//		left_2_bottom = down_idx-left_idx; // 左肩到底的索引差值
//		/*if (left_2_bottom<9)
//		{
//			left_idx= left_idx-5;
//		}*/
//		//if (left_2_bottom <10)
//		if (left_idx <3)
//		{
//			LeftMostIndex = true;
//			//left_idx = 0;
//		}
//		sandian_suoyin.left_index.push_back(left_idx);
//
//		pcl::PointXYZ left_point = yijieCloud->points[left_idx];//***********左点*******************
//		single_threePoint.leftShoulder = left_point;
//	}
//	
//	//if (down_point.z != 0)
//	//{
//	//	sandian_suoyin.left_index.push_back(left_idx); 
//	//	pcl::PointXYZ left_point = yijieCloud->points[left_idx];//***********左点*******************
//	//	single_threePoint.leftShoulder = left_point;
//	//}	
//	
//	std::vector<double> right_xielv;
//	int right_idx = nihe_cloud->size()-1;                 // 默认值 
//	if (down_idx+ bianlijiandianshu < nihe_cloud->size() - 1)
//	{
//		for (int i = down_idx; i < down_idx+ bianlijiandianshu; ++i)
//		{
//			double right_kerial = (nihe_cloud->points[down_idx].z - nihe_cloud->points[i + 1].z) / (nihe_cloud->points[down_idx].x - nihe_cloud->points[i + 1].x);
//			right_xielv.push_back(right_kerial);
//			/*double rightthreshould = ParamUi->editTorlance->text().toDouble();
//
//			if (right_kerial <= rightthreshould)
//			{
//				right_idx = i;
//				break;
//			}*/
//			/*else if(i== nihe_cloud->size() - 1)
//			{
//				right_idx = nihe_cloud->size()-1;
//				break;
//			}*/
//		}
//	}
//	else
//	{
//		for (int i = down_idx; i < nihe_cloud->size() - 1; ++i)
//		{
//			double right_kerial = (nihe_cloud->points[down_idx].z - nihe_cloud->points[i + 1].z) / (nihe_cloud->points[down_idx].x - nihe_cloud->points[i + 1].x);
//			right_xielv.push_back(right_kerial);
//			/*double rightthreshould = ParamUi->editTorlance->text().toDouble();
//
//			if (right_kerial <= rightthreshould)
//			{
//				right_idx = i;
//				break;
//			}*/
//			/*else if(i== nihe_cloud->size() - 1)
//			{
//				right_idx = nihe_cloud->size()-1;
//				break;
//			}*/
//		}
//	}
//	//for (int i = down_idx; i< nihe_cloud->size()-1; ++i)
//	//{
//	//	double right_kerial = (nihe_cloud->points[i].z - nihe_cloud->points[i+1].z) / (nihe_cloud->points[i].x - nihe_cloud->points[i+1].x);
//	//	double rightthreshould = ParamUi->editTorlance->text().toDouble();
//
//	//	if (right_kerial<= rightthreshould)
//	//	{
//	//		right_idx = i;
//	//		break;
//	//	}
//	//	/*else if(i== nihe_cloud->size() - 1)
//	//	{
//	//		right_idx = nihe_cloud->size()-1;
//	//		break;
//	//	}*/
//	//}
//	if (down_point.z != 0)
//	{
//		auto it_r = std::max_element(right_xielv.begin(), right_xielv.end());
//
//		double max_val = *it_r;                       // 最大值
//		right_idx = down_idx + std::distance(right_xielv.begin(), it_r); // 对应下标
//		//增加一个二次定位，利用夹角进行判断
//		right_2_bottom = right_idx - down_idx;
//		/*if (right_2_bottom<8)
//		{
//			right_idx = right_idx + 6;
//		}*/
//		if (right_idx > nihe_cloud->size() - 4)
//		//if (right_idx==nihe_cloud->size()-1)
//		{
//			RightMostIndex = true;
//			//right_idx = nihe_cloud->size() - 1;
//		}
//		sandian_suoyin.right_index.push_back(right_idx);
//		pcl::PointXYZ right_point = yijieCloud->points[right_idx];//***********右点*******************
//		single_threePoint.rightShoulder = right_point;
//	}
//	//if (down_point.z != 0)
//	//{
//	//	sandian_suoyin.right_index.push_back(right_idx); 
//	//	pcl::PointXYZ right_point = yijieCloud->points[right_idx];//***********右点*******************
//	//	single_threePoint.rightShoulder = right_point;
//	//}  
//	return single_threePoint;
//}
PolePieceMeasureWin::ThreePoint PolePieceMeasureWin::YIJie(pcl::PointCloud<pcl::PointXYZ>::Ptr  yijieCloud, int pinghuaxishu)//单独处理三节分成一节的情况
{
	if (!yijieCloud || yijieCloud->size() < 3)
	{
		return PolePieceMeasureWin::ThreePoint();
	}
	/*pcl::PointCloud<pcl::PointXYZ>::Ptr pinghua_cloud(new pcl::PointCloud<pcl::PointXYZ>); 
	pinghua_cloud->width = yijieCloud->size();
	pinghua_cloud->height = 1;
	pinghua_cloud->is_dense = true;*/
	double median_xishu = ParamUi->editMediaFilters->text().toDouble();
	auto median_A = medianFilterZ(yijieCloud, median_xishu);
	auto pinghua_cloud = slidingAverageZ(yijieCloud, pinghuaxishu);
	pcl::PointCloud<pcl::PointXYZ>::Ptr nihe_cloud(new pcl::PointCloud<pcl::PointXYZ>);
	
	nihe_cloud = nihe_Roate(pinghua_cloud);
	if (!nihe_cloud || nihe_cloud->size() < 3)
	{
		return PolePieceMeasureWin::ThreePoint();
	}
	//思路：判断凹槽最低点，然后找到凹槽的肩点；
	PolePieceMeasureWin::ThreePoint single_threePoint;
	double min_z = std::numeric_limits<double>::max();
	int min_index = -1;
	int down_idx = -1;


	//左肩点和右肩点的索引与底点的差值
	int left_2_bottom = -1;
	int right_2_bottom = -1;
	// 遍历所有点
	for (size_t i = 0; i < nihe_cloud->size(); ++i) {
		if (nihe_cloud->points[i].z < min_z) {
			min_z = nihe_cloud->points[i].z;
			min_index = i;
		}
	}
	if (min_index < 0 || min_index >= static_cast<int>(nihe_cloud->size()))
	{
		return PolePieceMeasureWin::ThreePoint();
	}
	down_idx = min_index;
	pcl::PointXYZ down_point;
	//if ((yijieCloud->points[0].z - yijieCloud->points[down_idx].z) / (yijieCloud->points[0].x - yijieCloud->points[down_idx].x)>-0.005)//-0.084
	bool ok = false;
	float didianThreshold = InfoSuanFa.editGaoDuChaThreshold.toFloat(); //ui->editbottom->text().toFloat(&ok);
	
	int downIndexThreshold = ParamUi->editBottomIndex->text().toInt();
	int LeftIndexThreshold = ParamUi->editLeftShoulderIndex->text().toInt();
	int RightIndexThreshold = ParamUi->editRightShoulderIndex->text().toInt();
	if ((nihe_cloud->points[0].z - nihe_cloud->points[down_idx].z) < didianThreshold)//-0.008
	{
		down_point = yijieCloud->points[down_idx];
		down_point.z = -999;
		sandian_suoyin.down_index.push_back(down_idx);
		single_threePoint.downShoulder = down_point;
	}
	else
	{
		if (down_idx < downIndexThreshold)
		//if (down_idx < 4)
		{
			down_idx = downIndexThreshold;
			//down_idx = 4;
			LeftMostIndex = true;
			return PolePieceMeasureWin::ThreePoint(); 
		}
		int max_index = -1;
		if (down_idx > nihe_cloud->points.size() - downIndexThreshold)//if (down_idx > 178)
		//if (down_idx > nihe_cloud->points.size() - 4)//if (down_idx > 178)
		{
			max_index = nihe_cloud->points.size() - (downIndexThreshold - 1);//max_index = 179;
			RightMostIndex = true;
			return PolePieceMeasureWin::ThreePoint();
		}
		else
		{
			max_index = down_idx + downIndexThreshold;
			//max_index = down_idx + 4;
		}
		//加一个二次定位的功能，那就是比较一下前面和后面的点的Z值，找Z值的最小值索引
		std::vector<double> min_Z;
		for (int i = down_idx - downIndexThreshold; i < max_index; i++)
		{
			min_Z.push_back(yijieCloud->points[i].z);
		}
		double z_min = std::numeric_limits<double>::max();
		int    i_min = -1;                 // 记录最小值对应的下标

		for (int i = down_idx - downIndexThreshold; i < max_index; ++i)
		{
			double z = yijieCloud->points[i].z;
			if (z < z_min)                 // 遇到更小的就更新
			{
				z_min = z;
				down_idx = i;
			}
		}
		down_point = yijieCloud->points[down_idx];
		sandian_suoyin.down_index.push_back(down_idx);
		single_threePoint.downShoulder = down_point;//*************低点***************** 

	}
	std::vector<double> left_xielv;
	int left_idx = 0;                 // 默认值 
	int bianlijiandianshu = ParamUi->editSlope->text().toInt();
	if (bianlijiandianshu < 1)
	{
		bianlijiandianshu = 1;
	}
	if (bianlijiandianshu > static_cast<int>(nihe_cloud->size()))
	{
		bianlijiandianshu = static_cast<int>(nihe_cloud->size());
	}

	if (down_idx < bianlijiandianshu)
	{
		for (int i = down_idx; i > 1; --i)
		{

			double left_kerial = (nihe_cloud->points[down_idx].z - nihe_cloud->points[i - 1].z) / (nihe_cloud->points[down_idx].x - nihe_cloud->points[i - 1].x);
			left_xielv.push_back(left_kerial);
		}
	}
	else
	{
		for (int i = down_idx; i > down_idx - bianlijiandianshu; --i)
		{
			double left_kerial = (nihe_cloud->points[down_idx].z - nihe_cloud->points[i - 1].z) / (nihe_cloud->points[down_idx].x - nihe_cloud->points[i - 1].x);
			left_xielv.push_back(left_kerial);

		}
	}
	if (down_point.z != 0 && !left_xielv.empty())
	{
		auto it = std::min_element(left_xielv.begin(), left_xielv.end());

		// 2. 最小值
		double min_val = *it;

		// 3. 对应的序列号（下标）
		left_idx = down_idx - std::distance(left_xielv.begin(), it);
		left_2_bottom = down_idx - left_idx; // 左肩到底的索引差值

		//if (left_idx < 10)
		//if (left_idx < 4)
		if (left_idx < LeftIndexThreshold)
		{
			LeftMostIndex = true;
			//left_idx = 0;
		}
		if (left_idx >= 0 && left_idx < static_cast<int>(yijieCloud->size()))
		{
			sandian_suoyin.left_index.push_back(left_idx);
			pcl::PointXYZ left_point = yijieCloud->points[left_idx];//***********左点*******************
			single_threePoint.leftShoulder = left_point;
		}
	}
	std::vector<double> right_xielv;
	int right_idx = nihe_cloud->size() - 1;                 // 默认值 
	if (down_idx + bianlijiandianshu < nihe_cloud->size() - 1)
	{
		for (int i = down_idx; i < down_idx + bianlijiandianshu; ++i)
		{
			double right_kerial = (nihe_cloud->points[down_idx].z - nihe_cloud->points[i + 1].z) / (nihe_cloud->points[down_idx].x - nihe_cloud->points[i + 1].x);
			right_xielv.push_back(right_kerial);
		}
	}
	else
	{
		for (int i = down_idx; i < nihe_cloud->size() - 1; ++i)
		{
			double right_kerial = (nihe_cloud->points[down_idx].z - nihe_cloud->points[i + 1].z) / (nihe_cloud->points[down_idx].x - nihe_cloud->points[i + 1].x);
			right_xielv.push_back(right_kerial);
		}
	}
	if (left_xielv.empty() || right_xielv.empty())
	{
		return PolePieceMeasureWin::ThreePoint();
	}
	if (down_point.z != 0 && !right_xielv.empty())
	{
		auto it_r = std::max_element(right_xielv.begin(), right_xielv.end());

		double max_val = *it_r;                       // 最大值
		right_idx = down_idx + std::distance(right_xielv.begin(), it_r); // 对应下标
		//增加一个二次定位，利用夹角进行判断
		right_2_bottom = right_idx - down_idx;
		/*if (right_2_bottom<8)
		{
			right_idx = right_idx + 6;
		}*/
 		if (right_idx > nihe_cloud->size() - RightIndexThreshold)
 		//if (right_idx > nihe_cloud->size() - 4)
			//if (right_idx==nihe_cloud->size()-1)
		{
			RightMostIndex = true;
			//right_idx = nihe_cloud->size() - 1;
		}
		if (right_idx >= 0 && right_idx < static_cast<int>(yijieCloud->size()))
		{
			sandian_suoyin.right_index.push_back(right_idx);
			pcl::PointXYZ right_point = yijieCloud->points[right_idx];//***********右点*******************
			single_threePoint.rightShoulder = right_point;
		}
	}
	return single_threePoint;

}

PolePieceMeasureWin::ThreePoint PolePieceMeasureWin::singleRecongize(std::vector< pcl::PointCloud<pcl::PointXYZ>::Ptr>  threeJieCloud, int pinghuaxishu)
{
	PolePieceMeasureWin::ThreePoint vectorThreePoints; 
	// 左肩点和右肩点的距离
	auto pointDistance1 = [](const pcl::PointXYZ& p1,
		const pcl::PointXYZ& p2) -> float
		{
			return std::sqrt((p1.x - p2.x) * (p1.x - p2.x) +
				(p1.y - p2.y) * (p1.y - p2.y) +
				(p1.z - p2.z) * (p1.z - p2.z));
		};
	//点p到a,b连线的距离
	auto pointToLineDistance3D1 =
		[](const pcl::PointXYZ& a,
			const pcl::PointXYZ& b,
			const pcl::PointXYZ& p) -> float
		{
			// 向量 ab
			float abx = b.x - a.x;
			float aby = b.y - a.y;
			float abz = b.z - a.z;

			// 向量 ap
			float apx = p.x - a.x;
			float apy = p.y - a.y;
			float apz = p.z - a.z;

			// 点积 ab·ap
			float dot = abx * apx + aby * apy + abz * apz;

			// ab 长度平方
			float len2 = abx * abx + aby * aby + abz * abz;
			if (len2 < std::numeric_limits<float>::epsilon())
				return std::sqrt(apx * apx + apy * apy + apz * apz); // a==b，退化为到点距离

			// 投影比例 t
			float t = dot / len2;
			t = std::fmax(0.0f, std::fmin(1.0f, t));               // 钳位到线段内

			// 垂足 q = a + t*ab
			float qx = a.x + t * abx;
			float qy = a.y + t * aby;
			float qz = a.z + t * abz;

			// 返回 p 到 q 的距离
			float dx = p.x - qx;
			float dy = p.y - qy;
			float dz = p.z - qz;
			return std::sqrt(dx * dx + dy * dy + dz * dz);
		};
	for (int i = 0; i < threeJieCloud.size(); ++i)
	{
		PolePieceMeasureWin::ThreePoint single_threePoint;
		single_threePoint = YIJie(threeJieCloud[i], pinghuaxishu);
		if (single_threePoint.downShoulder.z != -999)
		{
			vectorThreePoints = single_threePoint;
			//屏蔽掉  后面会算一遍   粗定位先不算了
			/*double width = pointDistance1(single_threePoint.leftShoulder, single_threePoint.rightShoulder);
			double depth = pointToLineDistance3D1(single_threePoint.leftShoulder, single_threePoint.rightShoulder, single_threePoint.downShoulder);
			width=1000* width+InfoSuanFa.edit_Width_A_Coefficient.toFloat();
			depth =1000* depth+ InfoSuanFa.edit_Depth_A_Coefficient.toFloat();
 			Calucate_Width_Depth.m_width.push_back(width);
			Calucate_Width_Depth.m_depth.push_back(depth);*/
			_callOneTimes->success = true;
			break; //找到了就跳出循环
		}
		else
		{
			 
			_callOneTimes->success = false;
		}
		//PolePieceMeasureWin::ThreePoint single_threePoint;
		//single_threePoint = YIJie(threeJieCloud[i], pinghuaxishu);
		////if (i == threeJieCloud.size() - 1 && single_threePoint.downShoulder.z == 0)
		////{
		////	Calucate_Width_Depth.m_width.clear();
		////	Calucate_Width_Depth.m_depth.clear();
		////	centerPercent = centerPercent - 0.2;
		////	ParamUi->editROI_2->setText(QString::number(centerPercent));
		////	roi_cloud = roiAcquire(source_cloud, roiPercent, centerPercent);
		////	_callOneTimes->success = false;
		////	break;
		////	//return;
		////}
		//if (single_threePoint.downShoulder.z != 0)
		//{
		//	showResultPoint.push_back(threeJieCloud[i]);

		//	vectorThreePoints = single_threePoint;
		//	//屏蔽掉  后面会算一遍   粗定位先不算了
 	//		double width = pointDistance(single_threePoint.leftShoulder, single_threePoint.rightShoulder);
		//	double depth = pointToLineDistance3D(single_threePoint.leftShoulder, single_threePoint.rightShoulder, single_threePoint.downShoulder);

		//	Calucate_Width_Depth.m_width.push_back(width);
		//	Calucate_Width_Depth.m_depth.push_back(depth);
		//	_callOneTimes->success = true; 
		//	break;
		//}else
		//	_callOneTimes->success = false; 
	}
	return vectorThreePoints;

}

std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> PolePieceMeasureWin::separateCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr sourcedCloud)
{
	std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> input_vector;
	if (sourcedCloud && !sourcedCloud->empty())
	{
		std::map<float, pcl::PointCloud<pcl::PointXYZ>::Ptr> separateClouds;

		for (const auto& pt : sourcedCloud->points)
		{
			if (pt.z < -10)
			{
				continue;
			}
			if (separateClouds.find(pt.y) == separateClouds.end())//当前 Y 值第一次出现 → 新建一个空点云。
			{
				separateClouds[pt.y] = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
			}
			separateClouds[pt.y]->points.push_back(pt);//把该点放进对应 Y 值的那一层点云。 
		}

		//遍历map，设置点云属性，直接把智能指针放入vector
		for (auto& ptr : separateClouds)//按升序遍历 map 里的每一项；kv.first 是 Y 值，kv.second 是点云指针。
		{
			pcl::PointCloud<pcl::PointXYZ>::Ptr& pr = ptr.second;//起个别名，少打字。
			pr->width = static_cast<uint32_t>(pr->points.size());//把宽度设成点的数量。
			pr->height = 1;//高度为 1 → 明确这是“无组织”点云（简单列表）。
			pr->is_dense = true;
			input_vector.push_back(pr);
		}


	}
	return input_vector;

}
//多帧识别
 bool PolePieceMeasureWin::multifyRecognize(std::vector< pcl::PointCloud<pcl::PointXYZ>::Ptr>  multifyCloud, int pinghuaxishu)
{
	if (multifyCloud.empty() || !_callOneTimes)
	{
		return false;
	}

	const int totalFrames = static_cast<int>(multifyCloud.size());
	int sizenum = totalFrames;
	if (sizenum <= 0)
	{
		return false;
	}

	double editCloudShowDis = 0.001 * InfoSuanFa.editCloudShowDis.toFloat();
	if (!std::isfinite(editCloudShowDis) || editCloudShowDis <= 1e-9)
	{
		editCloudShowDis = 0.003;
	}

	const int slopeWindow = 10;
	const int minFramePoints = slopeWindow * 2 + 3;

	auto isFinitePoint = [](const pcl::PointXYZ& p) -> bool
	{
		return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
	};
	auto pointDistance = [](const pcl::PointXYZ& p1, const pcl::PointXYZ& p2) -> float
	{
		return std::sqrt((p1.x - p2.x) * (p1.x - p2.x) +
			(p1.y - p2.y) * (p1.y - p2.y) +
			(p1.z - p2.z) * (p1.z - p2.z));
	};
	auto pointToLineDistance3D = [](const pcl::PointXYZ& a, const pcl::PointXYZ& b, const pcl::PointXYZ& p) -> float
	{
		float abx = b.x - a.x;
		float aby = b.y - a.y;
		float abz = b.z - a.z;
		float apx = p.x - a.x;
		float apy = p.y - a.y;
		float apz = p.z - a.z;
		float dot = abx * apx + aby * apy + abz * apz;
		float len2 = abx * abx + aby * aby + abz * abz;
		if (len2 < std::numeric_limits<float>::epsilon())
			return std::sqrt(apx * apx + apy * apy + apz * apz);
		float t = dot / len2;
		t = std::fmax(0.0f, std::fmin(1.0f, t));
		float qx = a.x + t * abx;
		float qy = a.y + t * aby;
		float qz = a.z + t * abz;
		float dx = p.x - qx;
		float dy = p.y - qy;
		float dz = p.z - qz;
		return std::sqrt(dx * dx + dy * dy + dz * dz);
	};
	auto xToIndex = [editCloudShowDis](float x, int& idx) -> bool
	{
		double value = static_cast<double>(x) / editCloudShowDis;
		if (!std::isfinite(value) ||
			value < 0.0 ||
			value > static_cast<double>(std::numeric_limits<int>::max() - 20))
		{
			return false;
		}
		idx = static_cast<int>(value);
		return true;
	};

	if (!ID_SELECT.empty())
	{
		ID_SELECT.clear();
	}

	std::vector<PolePieceMeasureWin::ThreePoint> vectorThreePoints;
	vectorThreePoints.clear();
	for (int i = 0; i < sizenum; ++i)
	{
		if (!multifyCloud[i] || multifyCloud[i]->points.empty())
		{
			continue;
		}

		pcl::PointCloud<pcl::PointXYZ>::Ptr validCloud(new pcl::PointCloud<pcl::PointXYZ>);
		validCloud->points.reserve(multifyCloud[i]->points.size());
		float minX = std::numeric_limits<float>::max();
		float maxX = -std::numeric_limits<float>::max();
		for (const auto& pt : multifyCloud[i]->points)
		{
			if (!isFinitePoint(pt))
			{
				continue;
			}
			validCloud->points.push_back(pt);
			if (pt.x < minX) minX = pt.x;
			if (pt.x > maxX) maxX = pt.x;
		}
		validCloud->width = static_cast<uint32_t>(validCloud->points.size());
		validCloud->height = 1;
		validCloud->is_dense = true;

		if (validCloud->points.size() < static_cast<size_t>(minFramePoints))
		{
			continue;
		}
		if (!std::isfinite(maxX - minX) || (maxX - minX) < static_cast<float>(editCloudShowDis))
		{
			continue;
		}

		PolePieceMeasureWin::ThreePoint single_threePoint;
		try
		{
			//NineJie(validCloud);
			single_threePoint = singleRecongize(std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>{validCloud}, pinghuaxishu);
		}
		catch (...)
		{
			continue;
		}

		if (!_callOneTimes->success)
		{
			continue;
		}
		if (!isFinitePoint(single_threePoint.leftShoulder) ||
			!isFinitePoint(single_threePoint.rightShoulder) ||
			!isFinitePoint(single_threePoint.downShoulder))
		{
			continue;
		}

		pcl::PointCloud<pcl::PointXYZ>::Ptr erciCloud;
		if (i >= 0 && i < static_cast<int>(separate_clouds.size()))
		{
			erciCloud = separate_clouds[i];
		}

		if (erciCloud && erciCloud->points.size() >= static_cast<size_t>(slopeWindow + 2))
		{
			const int n = static_cast<int>(erciCloud->points.size());
			int left_x_index = -1;
			int right_x_index = -1;
			if (xToIndex(single_threePoint.leftShoulder.x, left_x_index) &&
				xToIndex(single_threePoint.rightShoulder.x, right_x_index) &&
				left_x_index >= slopeWindow &&
				left_x_index < n &&
				right_x_index >= 0 &&
				right_x_index + slopeWindow < n)
			{
				std::vector<double> left_xielv;
				std::vector<double> right_xielv;
				std::vector<int> left_point_index;
				std::vector<int> right_point_index;
				left_xielv.reserve(slopeWindow);
				right_xielv.reserve(slopeWindow);
				left_point_index.reserve(slopeWindow);
				right_point_index.reserve(slopeWindow);

				for (int j = left_x_index; j > left_x_index - slopeWindow; --j)
				{
					double dx = static_cast<double>(erciCloud->points[j].x) - erciCloud->points[j - 1].x;
					if (!std::isfinite(dx) || std::fabs(dx) < 1e-12)
					{
						continue;
					}
					double left_kerial = (static_cast<double>(erciCloud->points[j].z) - erciCloud->points[j - 1].z) / dx;
					if (!std::isfinite(left_kerial))
					{
						continue;
					}
					left_xielv.push_back(left_kerial);
					left_point_index.push_back(j);
				}
				for (int j = right_x_index; j < right_x_index + slopeWindow; ++j)
				{
					double dx = static_cast<double>(erciCloud->points[j].x) - erciCloud->points[j + 1].x;
					if (!std::isfinite(dx) || std::fabs(dx) < 1e-12)
					{
						continue;
					}
					double right_kerial = (static_cast<double>(erciCloud->points[j].z) - erciCloud->points[j + 1].z) / dx;
					if (!std::isfinite(right_kerial))
					{
						continue;
					}
					right_xielv.push_back(right_kerial);
					right_point_index.push_back(j);
				}

				if (!left_xielv.empty() && !right_xielv.empty())
				{
					double left_xielv_control = ParamUi->editRadius->text().toDouble();
					left_xielv_control = left_xielv_control * M_PI / 180.0;
					left_xielv_control = std::tan(left_xielv_control);

					double right_xielv_control = ParamUi->editTorlance->text().toDouble();
					right_xielv_control = right_xielv_control * M_PI / 180.0;
					right_xielv_control = std::tan(right_xielv_control);

					int min_left_index = left_point_index[0];
					auto left_min_it = std::min_element(left_xielv.begin(), left_xielv.end());
					min_left_index = left_point_index[std::distance(left_xielv.begin(), left_min_it)];
					bool left_found = false;
					for (size_t j = 0; j < left_xielv.size(); ++j)
					{
						if (left_xielv[j] >= left_xielv_control)
						{
							min_left_index = left_point_index[j];
							left_found = true;
							break;
						}
					}
					if (!left_found)
					{
						auto it = std::max_element(left_xielv.begin(), left_xielv.end());
						min_left_index = left_point_index[std::distance(left_xielv.begin(), it)];
					}

					int min_right_index = right_point_index[0];
					bool right_found = false;
					for (size_t j = 0; j < right_xielv.size(); ++j)
					{
						if (right_xielv[j] <= right_xielv_control)
						{
							min_right_index = right_point_index[j];
							right_found = true;
							break;
						}
					}
					if (!right_found)
					{
						auto it = std::min_element(right_xielv.begin(), right_xielv.end());
						min_right_index = right_point_index[std::distance(right_xielv.begin(), it)];
					}

					if (min_left_index >= 0 && min_left_index < n &&
						min_right_index >= 0 && min_right_index < n)
					{
						pcl::PointXYZ refinedLeft = erciCloud->points[min_left_index];
						pcl::PointXYZ refinedRight = erciCloud->points[min_right_index];
						if (isFinitePoint(refinedLeft) && isFinitePoint(refinedRight))
						{
							single_threePoint.leftShoulder = refinedLeft;
							single_threePoint.rightShoulder = refinedRight;
						}
					}
				}
			}
		}

		double width = pointDistance(single_threePoint.leftShoulder, single_threePoint.rightShoulder);
		double depth = pointToLineDistance3D(single_threePoint.leftShoulder, single_threePoint.rightShoulder, single_threePoint.downShoulder);
		if (!std::isfinite(width) || !std::isfinite(depth) || width <= 1e-6)
		{
			continue;
		}
		width = 1000 * width + InfoSuanFa.edit_Width_A_Coefficient.toFloat();
		depth = 1000 * depth + InfoSuanFa.edit_Depth_A_Coefficient.toFloat();
		if (!std::isfinite(width) || !std::isfinite(depth))
		{
			continue;
		}
		// 如果 theta 是角度，需要先转换
		double thetaDeg = InfoSuanFa.editCycleLineAngle.toFloat();
		double rad = qDegreesToRadians(thetaDeg);  // 角度 → 弧度
		double result2 = qCos(rad);                // 结果约为 0.5
		ID_SELECT.push_back(i);
		vectorThreePoints.push_back(single_threePoint);
		Calucate_Width_Depth.m_width.push_back(width* result2);
		Calucate_Width_Depth.m_depth.push_back(depth);
	}

	if (vectorThreePoints.empty())
	{
		_callOneTimes->success = false;
		return false;
	}
	_multifyRecognize = vectorThreePoints;
	return true;
}
//std::vector<PolePieceMeasureWin::ThreePoint> PolePieceMeasureWin::multifyRecognize(std::vector< pcl::PointCloud<pcl::PointXYZ>::Ptr>  multifyCloud ,int pinghuaxishu)
//{
//	int sizenum = multifyCloud.size();
//	if (ui->checkbox_roi->isChecked())
//	{
//		if (multifyCloud.size()>3)
//		{
//			sizenum = 3;
//
//		}else
//		{
//			sizenum = multifyCloud.size();
//
//		}
//	} 
//	else
//	{
//		sizenum = multifyCloud.size();
//	}
//	std::vector<PolePieceMeasureWin::ThreePoint> vectorThreePoints;
//	vectorThreePoints.clear();
//	for (size_t i = 0; i < sizenum; ++i)
//	{
// 		nihe_cloud= pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
//		//roi_cloud = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
//		//roi_cloud = roiAcquire(multifyCloud[i]);//划定一个ROI范围
// 		/*pcl::PointCloud<pcl::PointXYZ>::Ptr pinghua_cloud =slidingAverageZ(roi_cloud, pinghuaxishu);
//  		pinghua_cloud->width = source_cloud->size();
//		pinghua_cloud->height = 1;
//		pinghua_cloud->is_dense = true;
//		nihe_cloud = nihe_Roate(pinghua_cloud);*/
//		std::vector< pcl::PointCloud<pcl::PointXYZ>::Ptr> three_jie; 
//		three_jie.clear();
// 		three_jie = threeJie(multifyCloud[i]);//一帧分三块
//  		PolePieceMeasureWin::ThreePoint single_threePoint = singleRecongize(three_jie, pinghuaxishu);//单帧识别
//		 
//		ID_NEW.push_back(i);
//		vectorThreePoints.push_back(single_threePoint);   
//	}
//	return vectorThreePoints;
//}
PolePieceMeasureWin::ThreePoint2RGBcloud PolePieceMeasureWin::ThreePointToRGBcloud(std::vector<ThreePoint> _vectorThreePoint) 
{  
	for ( int i = 0; i < _vectorThreePoint.size();++i)
	{ 
			const auto& _ThreePoint = _vectorThreePoint[i];
			pcl::PointXYZRGB left_array_RGB;
			pcl::PointXYZRGB right_array_RGB;
			pcl::PointXYZRGB down_array_RGB;
			left_array_RGB.x = _ThreePoint.leftShoulder.x;
			left_array_RGB.y = _ThreePoint.leftShoulder.y;
			left_array_RGB.z = _ThreePoint.leftShoulder.z;
			left_array_RGB.r = 0;
			left_array_RGB.g = 255;
			left_array_RGB.b = 0;

			right_array_RGB.x = _ThreePoint.rightShoulder.x;
			right_array_RGB.y = _ThreePoint.rightShoulder.y;
			right_array_RGB.z = _ThreePoint.rightShoulder.z;
			right_array_RGB.r = 0;
			right_array_RGB.g = 255;
			right_array_RGB.b = 0;

			down_array_RGB.x = _ThreePoint.downShoulder.x;
			down_array_RGB.y = _ThreePoint.downShoulder.y;
			down_array_RGB.z = _ThreePoint.downShoulder.z;
			down_array_RGB.r = 255;
			down_array_RGB.g = 0;
			down_array_RGB.b = 0;

			_ThreePoint2RGBcloud.RGB_left_Cloud->points.push_back(left_array_RGB);
			_ThreePoint2RGBcloud.RGB_right_Cloud->points.push_back(right_array_RGB);
			_ThreePoint2RGBcloud.RGB_down_Cloud->points.push_back(down_array_RGB); 
	} 
	return _ThreePoint2RGBcloud;
}
bool PolePieceMeasureWin::StartRecongize(pcl::PointCloud<pcl::PointXYZ>::Ptr source_Cloud)
{ 
 	Init_Clear(); 
	int pinghuaxishu = InfoSuanFa.editPingHuaXiShu.toInt(); //ui->editPingHuaData->text().toInt();   
    separate_clouds = separateCloud(source_cloud);
	int N = static_cast<int>(separate_clouds.size());
	//source_cloud_Roi = mergeRange(separate_clouds, 0, N - ParamUi->editCheckThreshold->text().toInt()-1);
	//m_Spot_Check_Cloud_A = Seperate_Spot_Check_Cloud_A(source_Cloud, N- InfoSuanFa.editCheck_Spot_Num.toInt());
	_separateCloud =separateCloud(source_Cloud);//将一张带有多行点云分离成y值一致的单行点云 
    bool multyResult = multifyRecognize(_separateCloud, pinghuaxishu);//多组点云循环依次执行 
    return multyResult;
}
//std::vector<PolePieceMeasureWin::ThreePoint> PolePieceMeasureWin::StartRecongize(pcl::PointCloud<pcl::PointXYZ>::Ptr source_Cloud)
//{
//	Init_Clear();
//	int pinghuaxishu = InfoSuanFa.editPingHuaXiShu.toInt(); //ui->editPingHuaData->text().toInt();  
// 	std::vector< pcl::PointCloud<pcl::PointXYZ>::Ptr> _separateCloud =	separateCloud(roi_cloud);//将一张带有多行点云分离成y值一致的单行点云
//	std::vector<PolePieceMeasureWin::ThreePoint> _multifyRecognize = multifyRecognize(_separateCloud, pinghuaxishu);//多组点云循环依次执行 
//	Result_Show(); new_A_updateTable();
//	ShowThreeVectorPoint(ThreePointToRGBcloud(_multifyRecognize)); on_btnTestShow_clicked();
//	return _multifyRecognize;
//}
void PolePieceMeasureWin::Init_Clear()  
{
	m_SpotCheck_TableActive_A = false;
	m_SpotCheck_CurrentSlot_A = -1;
	if (!_ThreePoint2RGBcloud.RGB_down_Cloud->empty())_ThreePoint2RGBcloud.RGB_down_Cloud->clear(); 
	if(!_ThreePoint2RGBcloud.RGB_left_Cloud->empty())_ThreePoint2RGBcloud.RGB_left_Cloud->clear();
	if (!_ThreePoint2RGBcloud.RGB_right_Cloud->empty())_ThreePoint2RGBcloud.RGB_right_Cloud->clear(); 
	if (!Calucate_Width_Depth.m_width.empty())Calucate_Width_Depth.m_width.clear();
	if (!Calucate_Width_Depth.m_depth.empty())Calucate_Width_Depth.m_depth.clear();
	if (!ID_SELECT.empty())ID_SELECT.clear();
	if (!ID_NEW.empty())ID_NEW.clear();
	if (!_multifyRecognize.empty())_multifyRecognize.clear();
	if (!_separateCloud.empty())_separateCloud.clear();
	if (!separate_clouds.empty())separate_clouds.clear();
	if (!customPts.empty())customPts.clear();
	if (!customPts_bottom.empty())customPts_bottom.clear();
	if (!showResultPoint.empty())showResultPoint.clear();
 	ui->Single_A_PointShow->clearCustomPoints();
 	RightMostIndex = false;
	LeftMostIndex = false; 
	//    /* 第一列：宽度 */
	ui->tb_Widget_A->setItem(0, 1, new QTableWidgetItem(""));
	ui->tb_Widget_A->setItem(1, 1, new QTableWidgetItem(""));
	ui->tb_Widget_A->setItem(2, 1, new QTableWidgetItem(""));
	ui->tb_Widget_A->setItem(0, 0, new QTableWidgetItem(QStringLiteral("平均宽度")));
	ui->tb_Widget_A->setItem(1, 0, new QTableWidgetItem(QStringLiteral("最大宽度")));
	ui->tb_Widget_A->setItem(2, 0, new QTableWidgetItem(QStringLiteral("最小宽度")));
  
	ui->tb_Widget_A->setItem(0, 2, new QTableWidgetItem(QStringLiteral("平均深度")));
	ui->tb_Widget_A->setItem(1, 2, new QTableWidgetItem(QStringLiteral("最大深度")));
	ui->tb_Widget_A->setItem(2, 2, new QTableWidgetItem(QStringLiteral("最小深度")));
	ui->tb_Widget_A->setItem(0, 3, new QTableWidgetItem(""));
	ui->tb_Widget_A->setItem(1, 3, new QTableWidgetItem(""));
	ui->tb_Widget_A->setItem(2, 3, new QTableWidgetItem(""));
	ui->labelMeanWidth->setText("");
	ui->labelMaxWidth->setText("");
	ui->labelMinWidth->setText("");
	ui->labelMeanDepth->setText("");
	ui->labelMaxDepth->setText("");
	ui->labelMinDepth->setText(""); 
	ui->tableFrame->clearContents();
	ui->tableFrame->setRowCount(0);
}
void PolePieceMeasureWin::Result_A_Show()//结果显示
{
	int idx_max = 0;
	if (!Calucate_Width_Depth.m_width.empty()) {
		auto minmax_width = std::minmax_element(Calucate_Width_Depth.m_width.begin(), Calucate_Width_Depth.m_width.end());
		Calucate_Width_Depth.m_min_width = *minmax_width.first;
		Calucate_Width_Depth.m_max_width = *minmax_width.second;
		Calucate_Width_Depth.m_mean_width = std::accumulate(Calucate_Width_Depth.m_width.begin(), Calucate_Width_Depth.m_width.end(), 0.0) / Calucate_Width_Depth.m_width.size();
		// 关键：求最大值的索引
		//Calucate_Width_Depth.m_min_width = calTransform(Calucate_Width_Depth.m_min_width, InfoSuanFa.editCycleLineAngle.toDouble());
		//Calucate_Width_Depth.m_max_width = calTransform(Calucate_Width_Depth.m_max_width, InfoSuanFa.editCycleLineAngle.toDouble());
		//Calucate_Width_Depth.m_mean_width = calTransform(Calucate_Width_Depth.m_mean_width, InfoSuanFa.editCycleLineAngle.toDouble());
	}
	if (!Calucate_Width_Depth.m_depth.empty()) {
		auto minmax_depth = std::minmax_element(Calucate_Width_Depth.m_depth.begin(), Calucate_Width_Depth.m_depth.end());
		Calucate_Width_Depth.m_min_depth = *minmax_depth.first;
		Calucate_Width_Depth.m_max_depth = *minmax_depth.second;
		Calucate_Width_Depth.m_mean_depth = std::accumulate(Calucate_Width_Depth.m_depth.begin(), Calucate_Width_Depth.m_depth.end(), 0.0) / Calucate_Width_Depth.m_depth.size();
	}
	auto ToPoint2Data = [](double v) -> QString {
		std::ostringstream o;
		o << std::fixed << std::setprecision(2) << v << "um ";
		return QString::fromStdString(o.str());
		};
	double m_mean_width = calTransform(Calucate_Width_Depth.m_mean_width, 0);
	double m_max_width = calTransform(Calucate_Width_Depth.m_max_width,0);
	double m_min_width = calTransform(Calucate_Width_Depth.m_min_width, 0);
	QString meanWidth = ToPoint2Data(m_mean_width);
	QString maxWidth = ToPoint2Data(m_max_width);
	QString minWidth = ToPoint2Data(m_min_width);
	 
	QString meanDepth = ToPoint2Data(Calucate_Width_Depth.m_mean_depth);
	QString maxDepth = ToPoint2Data(Calucate_Width_Depth.m_max_depth);
	QString minDepth = ToPoint2Data(Calucate_Width_Depth.m_min_depth);
	qInfo() << ("meanWidth:" +QString::number(1.000 * Calucate_Width_Depth.m_mean_width, 'f', 2))
	<< ( "maxWidth:" + QString::number(1.000 * Calucate_Width_Depth.m_max_width, 'f', 2))
		<< ("minWidth:" + QString::number(1.000 * Calucate_Width_Depth.m_min_width, 'f', 2));
	
	qInfo() << ( "meanDepth:" +QString::number(1.000 * Calucate_Width_Depth.m_mean_depth, 'f', 2))
	<< ( "maxDepth:" + QString::number(1.000 * Calucate_Width_Depth.m_max_depth, 'f', 2))
		<< ( "minDepth:" + QString::number(1.000 * Calucate_Width_Depth.m_min_depth, 'f', 2)); 
	
	_callOneTimes->class_A_B.Result_A.Measure_Depth_Result = 1.000 * Calucate_Width_Depth.m_mean_depth; 
	_callOneTimes->class_A_B.Result_A.Measure_Width_Result = 1.000 * Calucate_Width_Depth.m_mean_width;
	//    /* 第一列：宽度 */
	ui->tb_Widget_A->setItem(0, 1, new QTableWidgetItem(meanWidth));
	ui->tb_Widget_A->setItem(1, 1, new QTableWidgetItem(maxWidth));
	ui->tb_Widget_A->setItem(2, 1, new QTableWidgetItem(minWidth));
	ui->tb_Widget_A->setItem(0, 0, new QTableWidgetItem(QStringLiteral("平均宽度")));
	ui->tb_Widget_A->setItem(1, 0, new QTableWidgetItem(QStringLiteral("最大宽度")));
	ui->tb_Widget_A->setItem(2, 0, new QTableWidgetItem(QStringLiteral("最小宽度")));

	/* 第二列：空白，不用填 */ 
	/* 第三列：深度 */
	ui->tb_Widget_A->setItem(0, 2, new QTableWidgetItem(QStringLiteral("平均深度")));
	ui->tb_Widget_A->setItem(1, 2, new QTableWidgetItem(QStringLiteral("最大深度")));
	ui->tb_Widget_A->setItem(2, 2, new QTableWidgetItem(QStringLiteral("最小深度")));
	ui->tb_Widget_A->setItem(0, 3, new QTableWidgetItem(meanDepth));
	ui->tb_Widget_A->setItem(1, 3, new QTableWidgetItem(maxDepth));
	ui->tb_Widget_A->setItem(2, 3, new QTableWidgetItem(minDepth));
	ui->labelMeanWidth->setText(meanWidth);
	ui->labelMaxWidth->setText(maxWidth);
	ui->labelMinWidth->setText(minWidth);
	ui->labelMeanDepth->setText(meanDepth);
	ui->labelMaxDepth->setText(maxDepth);
	ui->labelMinDepth->setText(minDepth);
	// 判断并设置宽度标签样式
	auto setStyle = [](QLabel* label, bool highlight) {
		if (!highlight)
			label->setStyleSheet("color: red; font-weight: bold;");
		else
			label->setStyleSheet("color: rgb(0, 234, 0);");
		};
	//InfoSuanFa.editDetectedWidthMin.toDouble() <= width_avg <= InfoSuanFa.editDetectedWidthMax.toDouble()
	setStyle(ui->labelMeanWidth,  InfoSuanFa.editDetectedWidthMin.toDouble() <= m_mean_width <= InfoSuanFa.editDetectedWidthMax.toDouble());
	setStyle(ui->labelMaxWidth, InfoSuanFa.editDetectedWidthMin.toDouble() <= m_max_width <= InfoSuanFa.editDetectedWidthMax.toDouble());
	setStyle(ui->labelMinWidth, InfoSuanFa.editDetectedWidthMin.toDouble() <= m_min_width <= InfoSuanFa.editDetectedWidthMax.toDouble());

	// 判断并设置深度标签样式
	setStyle(ui->labelMeanDepth, InfoSuanFa.editDetectedDepthMin.toDouble() <= Calucate_Width_Depth.m_mean_depth <= InfoSuanFa.editDetectedDepthMax.toDouble());
	setStyle(ui->labelMaxDepth, InfoSuanFa.editDetectedDepthMin.toDouble() <= Calucate_Width_Depth.m_max_depth <= InfoSuanFa.editDetectedDepthMax.toDouble());
	setStyle(ui->labelMinDepth, InfoSuanFa.editDetectedDepthMin.toDouble() <= Calucate_Width_Depth.m_min_depth <= InfoSuanFa.editDetectedDepthMax.toDouble());
	bool A_Width_R = InfoSuanFa.editDetectedWidthMin.toDouble() <= m_mean_width && m_mean_width <= InfoSuanFa.editDetectedWidthMax.toDouble();
	bool A_Depth_R = InfoSuanFa.editDetectedDepthMin.toDouble() <= 1.000*Calucate_Width_Depth.m_mean_depth && 1.000*Calucate_Width_Depth.m_mean_depth <= InfoSuanFa.editDetectedDepthMax.toDouble();
	bool Fina_R = A_Width_R && A_Depth_R;
	
	//// 添加自定义点，颜色绿色，半径8
	//QVector<QPointF> customPts;
	////customPts.clear();
	//QVector<QPointF> customPts_bottom;
	////customPts_bottom.clear();
	if (_multifyRecognize.empty() || ID_SELECT.empty()
		|| ID_SELECT[idx_max] < 0
		|| ID_SELECT[idx_max] >= static_cast<int>(separate_clouds.size())
		|| !separate_clouds[ID_SELECT[idx_max]])
	{
		ui->Single_A_PointShow->clearCustomPoints();
		return;
	}
	customPts << QPointF(_multifyRecognize[idx_max].leftShoulder.x , _multifyRecognize[idx_max].leftShoulder.z) << QPointF(_multifyRecognize[idx_max].rightShoulder.x , _multifyRecognize[idx_max].rightShoulder.z);
	customPts_bottom << QPointF(_multifyRecognize[idx_max].downShoulder.x , _multifyRecognize[idx_max].downShoulder.z);
	//��ʾ��֡��ʱ�����ҵ���͵��Ǹ�λ�õ�Xֵ��Ȼ�󽫿���ӳ���ԭ���ĵ��Ƶ����кţ�Ȼ��������к�����ȡROI��������ʾ��//separate_clouds
	//int index = qRound(_multifyRecognize[ID_SELECT[idx_max]].downShoulder.x / 0.003);JZW
	int index = qRound(_multifyRecognize[idx_max].downShoulder.x / (0.001 * InfoSuanFa.editCloudShowDis.toFloat()));
	pcl::PointCloud<pcl::PointXYZ>::Ptr slice(new pcl::PointCloud<pcl::PointXYZ>);
	const int frameId = ID_SELECT[idx_max];
	const int pointCountsPointsPicture = InfoSuanFa.editSinglePointsPiture.toInt();

	const int pointCount = static_cast<int>(separate_clouds[frameId]->points.size());
	const int start = std::max(0, index - pointCountsPointsPicture);
	const int end = std::min(pointCount, index + pointCountsPointsPicture);//editSinglePointsPiture
	if (start >= end)
	{
		ui->Single_A_PointShow->setPointCloud(slice);
		return;
	}
	slice->points.assign(separate_clouds[frameId]->points.begin() + start,
		separate_clouds[frameId]->points.begin() + end);
	slice->width = slice->points.size();
	slice->height = 1;
	slice->is_dense = separate_clouds[frameId]->is_dense;
	ui->Single_A_PointShow->addCustomPoints(customPts, Qt::green, 5);
	ui->Single_A_PointShow->addCustomPoints(customPts_bottom, Qt::red, 5);
	ui->Single_A_PointShow->setPointCloud(slice);
	//ui->Single_A_PointShow->setPointCloud(showResultPoint[0]);
	//Fina_R = A_Width_R && A_Depth_R;
	if (!A_Width_R && A_Depth_R)
	{
		ui->Result_A->setText(QStringLiteral("NG"));
		ui->Result_A->setStyleSheet(QStringLiteral("color: rgb(255,0,0);"));          // 红色 
		//给服务器发送OK信号 片数+缓存距离  例如：3D1,RESULT,12,12.35,OK\r\n
		_callOneTimes->class_A_B.State_A = CallOneTimes::SYS_RESULT_FEEDBACK;
		double huancunjuli_A = _callOneTimes->class_A_B.Result_A.Number_CameraHuanCunDis;
		double huancunjuli_B = _callOneTimes->class_A_B.Result_B.Number_CameraHuanCunDis;
		send2DVisionCommand(QStringLiteral("3D1,RESULT,%1,%2,%3,NGend").arg(_callOneTimes->class_A_B.Result_A.Number_CameraCaptures).arg(huancunjuli_A).arg(huancunjuli_B));
		plc->setCamera1Result(13.0f); 

		const QString saveDir = CreateOkNgTimeDir(ParamUi->editOutPath->text(), false);
		QString path = saveDir + "/W_NG.ply";//创建 年月日/OK|NG/时刻 目录;//创建 年月日/OK|NG/时刻 目录
		int result = pcl::io::savePLYFileBinary(path.toStdString(), *source_cloud);
		if (result != 0)
		{
			RecordData(QStringLiteral("W_NG点云保存失败"), 2);
		}
		saveCurrentRecipeToDir(saveDir);//把当前算法执行的配方文件一起保存到结果目录
	}else if(A_Width_R && !A_Depth_R)
	{
		ui->Result_A->setText(QStringLiteral("NG"));
		ui->Result_A->setStyleSheet(QStringLiteral("color: rgb(255,0,0);"));          // 红色 
		//给服务器发送OK信号 片数+缓存距离  例如：3D1,RESULT,12,12.35,OK\r\n
		_callOneTimes->class_A_B.State_A = CallOneTimes::SYS_RESULT_FEEDBACK;
		double huancunjuli_A = _callOneTimes->class_A_B.Result_A.Number_CameraHuanCunDis;
		double huancunjuli_B = _callOneTimes->class_A_B.Result_B.Number_CameraHuanCunDis;
		send2DVisionCommand(QStringLiteral("3D1,RESULT,%1,%2,%3,NGend").arg(_callOneTimes->class_A_B.Result_A.Number_CameraCaptures).arg(huancunjuli_A).arg(huancunjuli_B));
		plc->setCamera1Result(12.0f);
		//QString path = CreateOkNgTimeDir(ParamUi->editOutPath->text(), false) + "/D_NG.ply";//创建 年月日/OK|NG/时刻 目录;//创建 年月日/OK|NG/时刻 目录
		const QString saveDir = CreateOkNgTimeDir(ParamUi->editOutPath->text(), false);
		QString path = saveDir + "/D_NG.ply";//创建 年月日/OK|NG/时刻 目录;//创建 年月日/OK|NG/时刻 目录


		int result = pcl::io::savePLYFileBinary(path.toStdString(), *source_cloud);
		if (result != 0)
		{
			RecordData(QStringLiteral("D_NG点云保存失败"), 2);
		}
		saveCurrentRecipeToDir(saveDir);//把当前算法执行的配方文件一起保存到结果目录

	}
	else if (Fina_R)
	{
		ui->Result_A->setText(QStringLiteral("OK"));
		ui->Result_A->setStyleSheet(QStringLiteral("color: rgb(0,255,0);"));     // 绿色
		//给服务器发送OK信号 片数+缓存距离  例如：3D1,RESULT,12,12.35,OK\r\n
		_callOneTimes->class_A_B.State_A = CallOneTimes::SYS_RESULT_FEEDBACK;
		double huancunjuli_A = _callOneTimes->class_A_B.Result_A.Number_CameraHuanCunDis;
		double huancunjuli_B = _callOneTimes->class_A_B.Result_B.Number_CameraHuanCunDis;
		send2DVisionCommand(QStringLiteral("3D1,RESULT,%1,%2,%3,OKend").arg(_callOneTimes->class_A_B.Result_A.Number_CameraCaptures).arg(huancunjuli_A).arg(huancunjuli_B));
		plc->setCamera1Result(10.0f);
		//RecordData(QStringLiteral("给PLC D2316(REAL)写 %1").arg(10.0), 2);
		//QString path = CreateOkNgTimeDir(ParamUi->editOutPath->text(), true) + "/OK.ply";
		const QString saveDir = CreateOkNgTimeDir(ParamUi->editOutPath->text(), true);
		QString path = saveDir + "/OK.ply";//创建 年月日/OK|NG/时刻 目录;//创建 年月日/OK|NG/时刻 目录
		int result = pcl::io::savePLYFileBinary(path.toStdString(), *source_cloud);
		if (result != 0)
		{
			RecordData(QStringLiteral("OK点云保存失败"), 2);
		}
		saveCurrentRecipeToDir(saveDir);//把当前算法执行的配方文件一起保存到结果目录

	}
	else
	{
		ui->Result_A->setText(QStringLiteral("NG"));
		ui->Result_A->setStyleSheet(QStringLiteral("color: rgb(255,0,0);"));          // 红色 
		//给服务器发送OK信号 片数+缓存距离  例如：3D1,RESULT,12,12.35,OK\r\n
		_callOneTimes->class_A_B.State_A = CallOneTimes::SYS_RESULT_FEEDBACK;
		double huancunjuli_A = _callOneTimes->class_A_B.Result_A.Number_CameraHuanCunDis;
		double huancunjuli_B = _callOneTimes->class_A_B.Result_B.Number_CameraHuanCunDis;
		send2DVisionCommand(QStringLiteral("3D1,RESULT,%1,%2,%3,NGend").arg(_callOneTimes->class_A_B.Result_A.Number_CameraCaptures).arg(huancunjuli_A).arg(huancunjuli_B));
		plc->setCamera1Result(11.0f);
		//QString path = CreateOkNgTimeDir(ParamUi->editOutPath->text(), false) + "/NG.ply";//创建 年月日/OK|NG/时刻 目录;//创建 年月日/OK|NG/时刻 目录
		
		const QString saveDir = CreateOkNgTimeDir(ParamUi->editOutPath->text(), false);
		QString path = saveDir + "/NG.ply";//创建 年月日/OK|NG/时刻 目录;//创建 年月日/OK|NG/时刻 目录
		
		int result = pcl::io::savePLYFileBinary(path.toStdString(), *source_cloud);
		if (result != 0)
		{
			RecordData(QStringLiteral("NG点云保存失败"), 2);
		}
		saveCurrentRecipeToDir(saveDir);//把当前算法执行的配方文件一起保存到结果目录

	}
}
void PolePieceMeasureWin::ShowThreeVectorPoint(PolePieceMeasureWin::ThreePoint2RGBcloud _ThreePoint2RGBcloud)
{
	if (ui->checkbox_roi->isChecked())
	{
		updateViewer(roi_cloud, _ThreePoint2RGBcloud.RGB_left_Cloud, _ThreePoint2RGBcloud.RGB_right_Cloud, _ThreePoint2RGBcloud.RGB_down_Cloud);
	}
	else
	{
		updateViewer(source_cloud, _ThreePoint2RGBcloud.RGB_left_Cloud, _ThreePoint2RGBcloud.RGB_right_Cloud, _ThreePoint2RGBcloud.RGB_down_Cloud);
	}
}
pcl::PointCloud<pcl::PointXYZ>::Ptr PolePieceMeasureWin::nihe_Roate(pcl::PointCloud<pcl::PointXYZ>::Ptr inputCloud)
{
	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
	*cloud_filtered = *inputCloud;  // 直接赋值复制点云数据
	pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
	sor.setInputCloud(cloud_filtered);
	sor.setMeanK(50);            // 计算每个点邻域点数
	sor.setStddevMulThresh(1.0); // 标准差倍数阈值，越小越严格
	sor.filter(*cloud_filtered);


	//// RANSAC直线拟合
	//pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
	//pcl::SACSegmentation<pcl::PointXYZ> seg;
	//double dist = ui->editRANSAC->text().toDouble(); // 直线拟合距离阈值
	//if (dist < 0.01)dist = 0.01;
	//if (dist > 100)dist = 100;
	//seg.setOptimizeCoefficients(true);
	//seg.setModelType(pcl::SACMODEL_LINE);
	//seg.setMethodType(pcl::SAC_RANSAC);
	//seg.setDistanceThreshold(dist);
	//seg.setMaxIterations(5000);  // 最大迭代次数
	//seg.setInputCloud(cloud_filtered);
	//seg.segment(*inliers, *coefficients);

	//// coefficients->values: [点x, 点y, 点z, 方向x, 方向y, 方向z]
	//if (coefficients->values.size() < 6) {
	//	//ui->statusLabel->setAnimatedText(QStringLiteral("RANSAC拟合失败"));
	//	return nullptr; // 拟合失败
	//}
	//if (inliers->indices.size() < 10) {
	//	//ui->statusLabel->setAnimatedText(QStringLiteral("内点数过少"));
	//	return nullptr; // 内点数过少
	//}

	//// 粗拟合直线方向（近似主方向）
	//Eigen::Vector3d line_dir(coefficients->values[3], coefficients->values[4], coefficients->values[5]);
	//line_dir.normalize();
	//Eigen::Vector3f line_dir_f(line_dir[0], line_dir[1], line_dir[2]); // double->float转换
	//line_dir_f.normalize();

	//// 计算夹角阈值的余弦值
	//Eigen::Vector3f ref_dir(1.0f, 0.0f, 0.0f);
	//pcl::PointCloud<pcl::PointXYZ>::Ptr Cloud(new pcl::PointCloud<pcl::PointXYZ>);
 //
	//// 计算旋转角度绕 Y 轴
	//float angle = std::atan2(line_dir_f.z(), line_dir_f.x());
	//Eigen::AngleAxisf angle_axis(angle, Eigen::Vector3f::UnitY());
	//Eigen::Matrix3f rotation = angle_axis.toRotationMatrix();// 绕 Y 轴旋转矩阵
	//Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
 // 	// 构造齐次变换矩阵
	//transform.block<3, 3>(0, 0) = rotation;

	//// 应用变换
	//pcl::transformPointCloud(*inputCloud, *Cloud, transform);
 //	return Cloud;

	// Step 1: PCA获取主方向（在XZ平面内）
	pcl::PCA<pcl::PointXYZ> pca;
	pca.setInputCloud(cloud_filtered);
	//Eigen::Vector3f eigen_vector = pca.getEigenVectors(0); // 最大方差方向
	Eigen::Matrix3f eigen_vectors = pca.getEigenVectors();   // 3×3 矩阵，列向量按特征值降序
	Eigen::Vector3f main_direction = eigen_vectors.col(0);
	// Step 2: 投影到XZ平面（Y=0），忽略Y分量
	Eigen::Vector2f direction(main_direction[0], main_direction[2]);
	direction.normalize();

	// Step 3: 计算与X轴的夹角
	Eigen::Vector2f x_axis(1.0f, 0.0f);
	float angle = std::atan2(direction[1], direction[0]); // 弧度
	float rotation_angle = angle;// +InfoSuanFa.editAngle.toFloat(); // 反向旋转，使其对齐X轴

	// Step 4: 构造绕Y轴的旋转矩阵
	Eigen::Affine3f transform = Eigen::Affine3f::Identity();
	transform.rotate(Eigen::AngleAxisf(rotation_angle, Eigen::Vector3f::UnitY()));

	// Step 5: 应用变换
	pcl::PointCloud<pcl::PointXYZ>::Ptr aligned_cloud(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::transformPointCloud(*inputCloud, *aligned_cloud, transform);

	return aligned_cloud;
}
double PolePieceMeasureWin::calTransform(double length, double angle)
{
	const double radians = angle * M_PI / 180.0;
	return length * std::cos(radians);
}

pcl::PointCloud<pcl::PointXYZ>::Ptr PolePieceMeasureWin::slidingAverageZ(
	const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, int half_w) {
	// 创建输出点云
	pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>(*cloud));
	int half_window = half_w / 2;
	int n = cloud->size();

	for (int i = 0; i < n; ++i) {
		double sum_z = 0.0;
		int count = 0;

		// 计算前后窗口内点的Z值和
		for (int j = -half_window; j <= half_window; ++j) {
			int idx = i + j;
			if (idx >= 0 && idx < n) {
				sum_z += cloud->points[idx].z;
				count++;
			}
		}

		// 设置平均Z值
		if (count > 0) {
			filtered_cloud->points[i].z = sum_z / count;
		}
	}

	return filtered_cloud;
}
pcl::PointCloud<pcl::PointXYZ>::Ptr PolePieceMeasureWin::medianFilterZ(
	const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, int half_w) {
	// 创建输出点云
	pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>(*cloud));
	int half_window = std::max(0, half_w / 2);
	int n = cloud->size();
	std::vector<float> window_z;
	window_z.reserve(half_window * 2 + 1);

	for (int i = 0; i < n; ++i) {
		window_z.clear();

		// 收集前后窗口内点的Z值
		for (int j = -half_window; j <= half_window; ++j) {
			int idx = i + j;
			if (idx >= 0 && idx < n) {
				window_z.push_back(cloud->points[idx].z);
			}
		}

		// 设置中值Z（偶数个取上中位数）
		if (!window_z.empty()) {
			size_t mid = window_z.size() / 2;
			std::nth_element(window_z.begin(), window_z.begin() + mid, window_z.end());
			filtered_cloud->points[i].z = window_z[mid];
		}
	}

	return filtered_cloud;
}
pcl::PointCloud<pcl::PointXYZ>::Ptr PolePieceMeasureWin::slash_line_deal_B(pcl::PointCloud<pcl::PointXYZ>::Ptr src_cloud, double roi_Percent, double center_Percent)//划线
{

	return nullptr;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr PolePieceMeasureWin::slash_line_deal_A(pcl::PointCloud<pcl::PointXYZ>::Ptr src_cloud, double roi_Percent,double center_Percent)//划线
{
	iniSettingParam();
	auto autoseparate_clouds = separateCloud(src_cloud);
	const int N = static_cast<int>(autoseparate_clouds.size());
	const int maxUseCount = InfoSuanFa.editPointStartFramNumSlade.toInt(); // 最大使用帧数
	const int useCount = std::min(N, maxUseCount);
	if (useCount <= 0)
	{
		if (maxUseCount <= 0)
		{
			RecordData(QStringLiteral("划线处理失败：斜线点云帧数为0，请检查参数/配方"), 2);
		}
		else
		{
			RecordData(QStringLiteral("划线处理失败：没有可用的点云帧"), 2);
		}
		return nullptr;
	}

	const double deltaTheta = InfoSuanFa.editCycleLineAngle.toDouble() * M_PI / 180.0;
	const double shiftMmPerFrame = std::tan(deltaTheta) * InfoSuanFa.editLineSpaceDistance.toDouble();

	double xMin = std::numeric_limits<double>::max();
	double xMax = -std::numeric_limits<double>::max();
	for (const auto& pt : autoseparate_clouds[0]->points)
	{
		xMin = std::min(xMin, static_cast<double>(pt.x));
		xMax = std::max(xMax, static_cast<double>(pt.x));
	}
	const double xRange = xMax - xMin;
	if (xRange <= 0.0)
	{
		return nullptr;
	}
	const double shiftPercentPerFrame = shiftMmPerFrame / xRange * 100.0;

	const double roiPercent = roi_Percent;
	const double centerPercent = center_Percent;
	std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> slash_clouds;
	slash_clouds.clear();
	pcl::PointCloud<pcl::PointXYZ>::Ptr merged_cloud(new pcl::PointCloud<pcl::PointXYZ>);
	for (int i = 0; i < useCount; i++)
	{
		pcl::PointCloud<pcl::PointXYZ>::Ptr roi_cloud = roiAcquire(
			autoseparate_clouds[i], roiPercent, centerPercent - shiftPercentPerFrame * i);
		slash_clouds.push_back(roi_cloud);
	}
	for (size_t i = 0; i < slash_clouds.size(); i++)
	{
		*merged_cloud += *slash_clouds[i];
	}
	//ui->openGLWidget_Result->showPointCloud(merged_cloud);
	return merged_cloud;
}

