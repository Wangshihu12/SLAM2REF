//
// Created by Miguel A. Vega-Torres 2024 miguel.vegatorres@gmail.com
//
#include "01.Slam2ref/Slam2ref.h"
/*// // // // // // // // // // // //
 * PART 2. Optimize graph
 */ // // // // // // // // // // // //

void Slam2ref::optimizeMultiSessionGraph(bool _toOpt)
{
    if (!_toOpt)
        return;
    /**
     * 这段代码使用iSAM2(增量平滑和映射)求解器来执行更新步骤。
     * 主要功能包括:
     * 1. 使用iSAM2算法进行图优化,将新的因子(gtSAMgraph)和初始估计(initialEstimate)添加到系统中
     * 2. 执行多次update()迭代更新,重新线性化并根据指定阈值更新解决方案
     * 3. 可以选择性地从系统中移除现有因子,并对某些变量进行约束或重新消除
     * 4. 整个过程类似于一个机械弹簧系统,我们要找到使系统能量最小的姿态配置
     * 5. 在图SLAM中,观测值是位姿之间的连接关系
     */

    // 执行iSAM2更新,添加新的因子和初始估计
    isam->update(gtSAMgraph, initialEstimate);
    
    // 多次迭代优化
    isam->update();
    isam->update();
    isam->update();
    isam->update();
    isam->update();

    // 计算所有变量的估计值
    // 这个delta是不完整的,因为它没有在wildfire_threshold以下更新
    // 如果只需要单个变量,使用calculateEstimate(const KEY&)会更快
    isamCurrentEstimate = isam->calculateEstimate();

    // 结果的边缘概率告诉我们基于累积的观测证据,我们对解决方案的信任程度

    // 清空gtSAMgraph和initialEstimate,为添加新的帧间回环做准备
    // 因为它们已经被添加到isam变量中,不再需要保留
    gtSAMgraph.resize(0);
    initialEstimate.clear();

    // 更新所有session的位姿
    updateSessionsPoses();

    // 调试信息输出
    if (is_display_debug_msgs_)
    {
        // 如果激活,控制台会显示类似以下内容:
        //      Current estimate: Values with 195 values:
        //      Value 1000000: (gtsam::Pose3) R:
        std::cout << "**********************************************" << std::endl;
        std::cout << "***** variable values after optimization *****" << std::endl;
        std::cout << std::endl;
        isamCurrentEstimate.print("Current estimate: ");
        std::cout << std::endl;
        // std::ofstream os("path/to/your/data/PoseGraphExample.dot");
        // gtSAMgraph.saveGraph(os, isamCurrentEstimate);
    }
} // optimizeMultiSessionGraph


// 这个函数负责在图优化后更新所有会话(sessions)的位姿
void Slam2ref::updateSessionsPoses()
{
    // 遍历所有会话
    for (auto &_sess_pair : sessions_)
    {
        auto &_sess = _sess_pair.second;

        // 如果是中心会话且设置了不修改中心会话的标志,则跳过更新
        if (_sess.is_central_session_ and do_not_edit_central_session_)
            continue; // 在这种情况下,中心会话的位姿将保持不变

        // 获取该会话的锚点节点变换
        // 使用会话索引生成锚点节点ID,从iSAM优化结果中获取对应的位姿变换
        gtsam::Pose3 anchor_transform = isamCurrentEstimate.at<gtsam::Pose3>(genAnchorNodeIdx(_sess.index_));
        // cout << anchor_transform << endl;
        
        // 使用锚点变换更新会话中所有关键帧的位姿
        _sess.updateKeyPoses(isam, anchor_transform);
    }
} // updateSessionsPoses
