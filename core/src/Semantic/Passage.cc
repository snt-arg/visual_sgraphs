/**
 * This file is part of Visual S-Graphs (vS-Graphs).
 * Copyright (C) 2023-2025 SnT, University of Luxembourg
 *
 * 📝 Authors: Ali Tourani, Saad Ejaz, Hriday Bavle, Jose Luis Sanchez-Lopez, and Holger Voos
 *
 * vS-Graphs is free software: you can redistribute it and/or modify it under the terms
 * of the GNU General Public License as published by the Free Software Foundation, either
 * version 3 of the License, or (at your option) any later version.
 *
 * This software is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY;
 * without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details: https://www.gnu.org/licenses/
 */

#include "Semantic/Passage.h"

namespace ORB_SLAM3
{
    Passage::Passage() : id(-1), opId(-1), opIdG(-1), width(0.0), height(0.0), passable(false),
                         centroid(Eigen::Vector3f::Zero()), passageType(passageVariant::UNDEFINED),
                         associateDoor(nullptr), numEvidences(0), numFailures(0),
                         verticalAxis(Eigen::Vector3d::Zero()), anchorKFBefore(nullptr),
                         anchorKFAfter(nullptr), mpMap(nullptr) {}
    Passage::~Passage() {}

    int Passage::getId() const
    {
        return id;
    }

    void Passage::setId(int value)
    {
        id = value;
    }

    int Passage::getOpId() const
    {
        return opId;
    }

    void Passage::setOpId(int value)
    {
        opId = value;
    }

    int Passage::getOpIdG() const
    {
        return opIdG;
    }

    void Passage::setOpIdG(int value)
    {
        opIdG = value;
    }

    bool Passage::isPassable() const
    {
        return passable;
    }

    void Passage::setPassable(bool value)
    {
        passable = value;
    }

    double Passage::getWidth() const
    {
        unique_lock<mutex> lock(mMutexPos);
        return width;
    }

    void Passage::setWidth(double value)
    {
        unique_lock<mutex> lock(mMutexPos);
        width = value;
    }

    double Passage::getHeight() const
    {
        unique_lock<mutex> lock(mMutexPos);
        return height;
    }

    void Passage::setHeight(double value)
    {
        unique_lock<mutex> lock(mMutexPos);
        height = value;
    }

    Passage::passageVariant Passage::getPassageType()
    {
        unique_lock<mutex> lock(mMutexType);
        return passageType;
    }

    void Passage::setPassageType(Passage::passageVariant newType)
    {
        unique_lock<mutex> lock(mMutexType);
        passageType = newType;
    }

    Eigen::Vector3f Passage::getCentroid() const
    {
        unique_lock<mutex> lock(mMutexPos);
        return centroid;
    }

    void Passage::setCentroid(const Eigen::Vector3f &value)
    {
        unique_lock<mutex> lock(mMutexPos);
        centroid = value;
    }

    ORB_SLAM3::Plane *Passage::getAssociateDoor() const
    {
        return associateDoor;
    }

    void Passage::setAssociateDoor(ORB_SLAM3::Plane *value)
    {
        associateDoor = value;
    }

    g2o::Plane3D Passage::getGlobalEquation() const
    {
        unique_lock<mutex> lock(mMutexPos);
        return globalEquation;
    }

    void Passage::setGlobalEquation(const g2o::Plane3D &value)
    {
        unique_lock<mutex> lock(mMutexPos);
        globalEquation = value;
    }

    std::vector<ORB_SLAM3::Plane *> Passage::getAssociateWalls() const
    {
        return associateWalls;
    }

    void Passage::addAssociateWall(ORB_SLAM3::Plane *value)
    {
        associateWalls.push_back(value);
    }

    int Passage::getNumEvidences() const
    {
        return numEvidences;
    }

    void Passage::addEvidence()
    {
        numEvidences++;
    }

    int Passage::getNumFailures() const
    {
        return numFailures;
    }

    void Passage::setNumFailures(int value)
    {
        numFailures = value;
    }

    Eigen::Vector3d Passage::getVerticalAxis() const
    {
        unique_lock<mutex> lock(mMutexPos);
        return verticalAxis;
    }

    void Passage::setVerticalAxis(const Eigen::Vector3d &value)
    {
        unique_lock<mutex> lock(mMutexPos);
        verticalAxis = value;
    }

    bool Passage::addCrossing(ORB_SLAM3::KeyFrame *kfBefore, ORB_SLAM3::KeyFrame *kfAfter)
    {
        // The latest crossing is used as the anchor of the passage
        anchorKFBefore = kfBefore;
        anchorKFAfter = kfAfter;

        // Returns true only if the crossing was not seen before (i.e., it is a new evidence)
        return crossings.insert(std::make_pair(kfBefore->mnId, kfAfter->mnId)).second;
    }

    int Passage::getNumCrossings() const
    {
        return crossings.size();
    }

    std::pair<ORB_SLAM3::KeyFrame *, ORB_SLAM3::KeyFrame *> Passage::getAnchorKeyFrames() const
    {
        return std::make_pair(anchorKFBefore, anchorKFAfter);
    }

    ORB_SLAM3::Map *Passage::getMap()
    {
        unique_lock<mutex> lock(mMutexMap);
        return mpMap;
    }

    void Passage::setMap(ORB_SLAM3::Map *pMap)
    {
        unique_lock<mutex> lock(mMutexMap);
        mpMap = pMap;
    }
}
