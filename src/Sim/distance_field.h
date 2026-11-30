#pragma once

// 有向距离场基础计算(论文第 3.3.2.1 / 2.2.4 节)。

#include "Sim/sim_types.h"

namespace camx::sim {

// 点到三角面片的最短无向距离(论文式 3-9~3-13 的鲁棒实现:最近点法)
double pointTriangleDistance(const Vec3& p, const Vec3& v0, const Vec3& v1,
                             const Vec3& v2);

// 射线-三角形求交(Möller–Trumbore,双面)。命中返回 true 并写 t(沿 dir 的系数)。
bool rayTriangleIntersect(const Vec3& origin, const Vec3& dir, const Vec3& v0,
                          const Vec3& v1, const Vec3& v2, double* t);

// 点在有向(水密)网格内/外判断:沿 +X 射线数交点,奇内偶外。
// 要求网格为闭合流形;非水密网格结果无意义。
bool pointInsideMesh(const TriMesh& mesh, const Vec3& p);

// 点到网格的有向距离(内负外正)。
double signedDistance(const TriMesh& mesh, const Vec3& p);

} // namespace camx::sim
