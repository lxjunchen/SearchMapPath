#include <string>
#include "SearchMapPath.h"

using namespace std;

const int MAXNUM = 4000;

int MAXINDEX = 10;

static int Matrix[MAXNUM][MAXNUM] = { 0 }; // 使用邻接矩阵记录地图连线的距离
static int Matrix2[MAXNUM][MAXNUM] = { 0 };// 使用邻接矩阵记录地图连线的角度


/*
转弯代价计算规则：
假设1:距离的单位是毫米(mm)
假设2:AGV的速度为0.5m/s,且转弯耗时4秒
转弯代价: 500*4 = 2000(mm)
*/
const int TURNCOST = 2000;

/*初始化地图信息
ps起点  pe终点
py连线类型：1单向 2双向
pa连线角度：1-360 
pd连线长度
*/
int IniMap1(int ps,int py,int pa,int pd,int pe)
{
	//检查地图数据的有效性
	if (ps >= MAXNUM || pe >= MAXNUM) return 0;
	if (ps <= 0 || pe <= 0 || pd <= 0) return 0;
	if (py != 1 && py != 2) return 0;

	Matrix[ps][pe] = pd;
	Matrix2[ps][pe] = pa;
	
	if (py == 2)
	{
		Matrix[pe][ps] = pd;				
		int b = pa + 180;
		if (b >= 360) b = b - 360;		
		Matrix2[pe][ps] = b;
	}

	if (ps > MAXINDEX) MAXINDEX = ps;
	if (pe > MAXINDEX) MAXINDEX = pe;

	Matrix[0][0] = 0;

	return 1;
    
}

//支持转弯代价的最短路径计算
void Dijkstra(int ctn, int v, int flen, int* filter, int* dist, int* prev)//
{
	//final[x]:表示顶点x使用标记
	// dist[x]:表示源点v到其他顶点x的最小累计权值
	// prev[x]:表示顶点x的前驱顶点的下标值

	//用于判断某点是否已计算过最短路径
	//初始所有顶点均未使用过
	int final[MAXNUM] = { 0 };

	int ff = 0;
	for (int i = 0; i < flen; ++i)
	{
		ff = filter[i];
		if (ff <= 0 || ff >= MAXNUM) continue;
		final[ff] = 2;//过滤不参与路径查找的顶点
	}


	//初始化源点的直连情况
	for (int i = 1; i <= ctn; ++i)
	{
		//初始源点到其他顶点的直连距离
		if (final[i] == 0 && Matrix[v][i] > 0)
		{
			dist[i] = Matrix[v][i];
		}

		//初始前置为源点的顶点
		if (dist[i] == 0)
			prev[i] = 0;//若源点与顶点i未直连(源点的前置为0)
		else
			prev[i] = v;//若直连，则前置即为源点
	}
	dist[v] = 0;//源点到源点距离为0
	final[v] = 1;//源点已使用

	// 依次在所有未放入S集合的顶点中，取最小累计距离的顶点，放入集合S中
	// 如果S集合中包含了所有的顶点，则dist记录了从源点到其他每个顶点最短路径长度

	// 注意:从第二个顶点开始，第一个为源点
	for (int i = 2; i <= ctn; ++i)
	{
		int min = INT_MAX;
		int m = v;

		//查找所有未使用的顶点中累计距离(权值)最小的顶点
		//其中dist[j]表示:源点到顶点j的累计距离
		for (int j = 1; j <= ctn; ++j)
		{
			if (final[j] == 0 && dist[j] > 0 && dist[j] < min)
			{
				m = j;//m表示源点到顶点m累计距离最小的[顶点编号]
				min = dist[j];
			}
		}
		final[m] = 1;//标记顶点m已使用

		for (int x = 1; x <= ctn; x++)
		{
			if ((final[x] == 0) && Matrix[m][x] > 0)
			{
				//计算源点v到点x的间接距离
				int newdist = dist[m] + Matrix[m][x];

				int p = prev[m];
				if (Matrix2[p][m] != Matrix2[m][x])
				{
					newdist = newdist + TURNCOST;//增加转弯代价
				}
				//1.当v与x之前【无连接】时更新
				//2.当新的间接距离比原来的间接距离【更短】时更新
				if (dist[x] == 0 || newdist <= dist[x])
				{
					dist[x] = newdist;
					prev[x] = m;
				}
			}
		}

	}
}

/*
支持动态过滤障碍站点列表的最短路径计算

v源点 u终点
flen障碍站点列表长度
filter 障碍站点列表
out 返回最短路径途径的顶点列表
return 返回最短路径途径的顶点数量
*/
int SearchMapPath(int v, int u, int flen, int* filter, int* out)
{
	if (Matrix[0][0] == 0) return 0;

	if (u > MAXINDEX || v > MAXINDEX)
	{
		return 0;
	}

	// 各数组都从下标1开始
	int dist[MAXNUM] = { 0 };// 表示当前点到源点的最短路径长度
	int prev[MAXNUM] = { 0 };// 记录当前点的前一个结点

	Dijkstra(MAXINDEX, v, flen, filter, dist, prev);

	int que[MAXNUM] = { 0 };
	int tot = 0;
	que[tot] = u;
	tot++;
	int tmp = prev[u];

	//从终点u到源点v反向查找
	while (tmp > 0 && tmp != v && tot < MAXNUM)
	{
		que[tot] = tmp;
		tot++;
		tmp = prev[tmp];
	}

	if (tmp == 0 || tmp != v)
	{
		//无路径
		return 0;
	}

	que[tot] = v;
	int k = 1;
	for (int i = tot; i >= 0; --i)
	{
		out[k] = que[i];
		
		k++;
	}
	//最短路径累计长度
	out[0] = dist[u];
	//最短路径途径的顶点数量
	return tot + 1;
}

//支持调度多台可用AGV时，动态计算那台可用AGV离当前取货点最近
int SearchMinPath(int u, int slen, int* source, int flen, int* filter, int* out)
{
	if (u > MAXINDEX)
	{
		return -1;
	}

	int v1 = INT_MAX;
	int tm = 0;

	for (int i = 0; i < slen; i++)
	{
		if (source[i] == 0) continue;

		int v2 = SearchMapPath(source[i], u, flen, filter, out);
		if (v2 > 0 && out[0] < v1)
		{
			v1 = out[0];
			tm = source[i];
		}
	}
	//返回最短路径对应的顶点
	return tm;
}

//地图初始化完成之后调用
int IniMap3(int n)
{
	Matrix[0][0] = n;
	return n;
}


