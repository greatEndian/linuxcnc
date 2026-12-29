/********************************************************************
* Description: tp3_names.h
*   Two planners in one module (tp3_two.c): the functions a planner
*   module offers to motion get another name in each of the two, so that
*   their sources stay as they are. TP3_WHO is own_ (tp3mod.c) or stk_
*   (LinuxCNC's own planner, stk_tp.c and stk_tcq.c); to be read before
*   tp.h.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TP3_NAMES_H
#define TP3_NAMES_H

#define TP3_JOIN2(a, b) a##b
#define TP3_JOIN(a, b) TP3_JOIN2(a, b)
#define TP3_NAME(f) TP3_JOIN(TP3_WHO, f)

#define tcqFull TP3_NAME(tcqFull)
#define tpAbort TP3_NAME(tpAbort)
#define tpActiveDepth TP3_NAME(tpActiveDepth)
#define tpAddCircle TP3_NAME(tpAddCircle)
#define tpAddJointLine TP3_NAME(tpAddJointLine)
#define tpAddLine TP3_NAME(tpAddLine)
#define tpAddRigidTap TP3_NAME(tpAddRigidTap)
#define tpClear TP3_NAME(tpClear)
#define tpCreate TP3_NAME(tpCreate)
#define tpEndOfPath TP3_NAME(tpEndOfPath)
#define tpGetExecId TP3_NAME(tpGetExecId)
#define tpGetExecTag TP3_NAME(tpGetExecTag)
#define tpGetGoalPos TP3_NAME(tpGetGoalPos)
#define tpGetJointPos TP3_NAME(tpGetJointPos)
#define tpGetMotionType TP3_NAME(tpGetMotionType)
#define tpGetPos TP3_NAME(tpGetPos)
#define tpGetQueueEndJoints TP3_NAME(tpGetQueueEndJoints)
#define tpIsDone TP3_NAME(tpIsDone)
#define tpJointSegmentsQueued TP3_NAME(tpJointSegmentsQueued)
#define tpMotData TP3_NAME(tpMotData)
#define tpMotFunctions TP3_NAME(tpMotFunctions)
#define tpMotKinematics TP3_NAME(tpMotKinematics)
#define tpPause TP3_NAME(tpPause)
#define tpQueueDepth TP3_NAME(tpQueueDepth)
#define tpResume TP3_NAME(tpResume)
#define tpRunCycle TP3_NAME(tpRunCycle)
#define tpSetAmax TP3_NAME(tpSetAmax)
#define tpSetAout TP3_NAME(tpSetAout)
#define tpSetCycleTime TP3_NAME(tpSetCycleTime)
#define tpSetDout TP3_NAME(tpSetDout)
#define tpSetId TP3_NAME(tpSetId)
#define tpSetPos TP3_NAME(tpSetPos)
#define tpSetRunDir TP3_NAME(tpSetRunDir)
#define tpSetSpindleSync TP3_NAME(tpSetSpindleSync)
#define tpSetTermCond TP3_NAME(tpSetTermCond)
#define tpSetVlimit TP3_NAME(tpSetVlimit)
#define tpSetVmax TP3_NAME(tpSetVmax)
#define tpTakeJointEnd TP3_NAME(tpTakeJointEnd)

#endif
