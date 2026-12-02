# 模型建立与求解

问题要求：已知某全向干扰源在一个检测点处测得的示向度，请给出第二个检测点的选择策略，以获得关于该干扰源较好的定位效果，并给出第二个检测点的候选区域。

先统一几个名词，对于测向机接受干扰源辐射场强误差范围 是一个2°、半径1000~1500m的扇形，为了确保所有干扰源都能检测到，我们把这个扇形固定为2°，1000m，超出的浮动部分不考虑。

对于这一问题，我们发现对于一个半径1000~1500m，而弧度仅为$\frac{\pi}{90}$的

以下$\theta=2°$ ,$ R$ 是所求多边形区域的外接圆半径，看情况取20，40，80，这是有讲究的。

我们对于以下三种区域称对，代入R=20 ，则不等式所包括区域称为某个区域的""好域""；

代入R=40 ，则不等式所包括区域称为某个区域的"次好域";

代入R=80 ，则不等式所包括区域称为某个区域的"次次好域";

以此类推。

原因是机器狗在机器狗携带的简易光学探测仪在距离干扰源不超过 20 米方可精确定位干扰源，并启动激光枪清除之。在某特定频道下，假设我们已经确定了多边形区域。机器狗在多边形外接圆半径R=20的情况下可以直接走到多边形的外接圆圆心，然后一定能一次清除。对于20<=R<=40的情况下，机器狗先找到外接圆的圆心，然后在圆心处再使用一次检测，这次检测一定能够让多边形的外接圆半径R下降到20以下，然后再找新的外接圆圆心，就必定能够清除。对于40<=R<=80，同理，至多使用两次检测和一次清除就能清除干扰源。

所以我们确定的可以获得关于该干扰源较好的定位效果的候选区域，可以是分成保证外接圆半径在20、40、80、160几个档

**接下来我们来讨论分块的好处**

关于这个扇形，半径为1000m~1500m，但1000m以外可能就会漏测干扰源，因此我们优先考虑0~1000m的，在扇形的半径0~1000m的部分，弧长仅为 $1000m \cdot \frac{\pi}{90} \approx  34.9066 m$  ，如果把这部分整体视作同一区域，这就可能出现这样的情况：**【示意图】** 当已经有一个扇形，确定另一个检测位置时。如果我们在中部测量，一个干扰源在中部，可能直接就让多边形的半径$R\le20m$了，然而如果这个干扰源在头部或者尾部，可能在中部测量只能让多边形的半径缩小到40m~80m，我们还要回到离头部或者尾部更近的点进行多次测量。而且如果全部都考虑，这样的区域，就使得上中下极差极大。

因此我们队伍提出了讲扇形一分为三的办法0~500m为尾部，500~1000m为头部，1000m~1500m为浮动区。

我们会对三个区域分别求其较优区域，并给出第二个检测点对于该区域的候选区域。如果要求给出所有区域满足多边形外接圆R满足R < $R'$  的区域，那么我们就对三个区域的每个区域满足 $ R' \le F_k(x,y) $的交集即可。

对于三个区域的候选区域判断如下：

##### 对于0~500m尾部区域的尾部 （如图）

我们把尾部区域分成尖端和头端

**尖端** 

结论：对于0~500m尾部区域的尾部 $ R \le \dfrac{\sqrt{X^2+Y^2}}{1+\frac{2\arctan\frac{X}{Y}}{\theta}}$  

推导过程：当 $\alpha >> \theta $  时，根据几何关系 ,$2R \approx \dfrac{\theta x}{\alpha} $ , 我们希望$ R = \frac{\theta x}{2\alpha} <=R'$ 

在xOy坐标系中，$ X = x \sin\left(\alpha - \frac{\theta}{2}\right)$,$ Y = x \cos\left(\alpha - \frac{\theta}{2}\right)$

得到 	$\frac{X}{Y} = \tan\left(\alpha - \frac{\theta}{2}\right) $   =>  $ \alpha = \arctan \left(\frac{X}{Y}\right)  + \frac{\theta}{2}$ 

另一个  $ x = \sqrt{X^2+Y^2}$

最终范围代入$\frac{\theta \sqrt{X^2+Y^2}}{2\arctan \left(\frac{X}{Y}\right)  + \theta }<=R' $  



**对于500米到1000米区域的头部**（如图）:

结论：$\left[\frac{1000(\sin\alpha-\sin2^\circ)-x\sin1^\circ}{\sin(\alpha+2^\circ)}\right]^2+\left[1000+\frac{x\sin1^\circ}{\sin(\alpha-2^\circ)}\right]^2-2\cos2^\circ\left[\frac{1000(\sin\alpha-\sin2^\circ)-x\sin1^\circ}{\sin(\alpha+2^\circ)}\right]\left[1000+\frac{x\sin1^\circ}{\sin(\alpha-2^\circ)}\right]\ge(2R)^2$

其中$ X= 1000\left[\sin(\alpha-1°)-\sin 1°\right] + x \sin \alpha$，$ Y= 1000\left[\cos1°-\cos (\alpha - 1°)\right] - x \sin \alpha$

推导过程：我们讨论的是有限扇形，半径1000m，总张角2°，第一个锥尖点，对称轴沿+Y方向，总张角$\theta = 2°$

由图示几何关系，可以得到坐标变换方程$ \begin{cases} X = 1000\left[\sin(\alpha - 1^\circ) - \sin1^\circ\right] + x\sin\alpha \\ Y = 1000\left[\cos1^\circ - \cos(\alpha - 1^\circ)\right] - x\cos\alpha \end{cases} $

我们可以得到几个交点坐标

根据近似，用余弦定理有

五、真正决定 $R$ 的四个交点
这是核心。

第一锥有两条边：  $\boldsymbol e_R,\ \boldsymbol e_L.$

第二锥有两条边：  $\boldsymbol f_R,\ \boldsymbol f_L.$

交叠区域在我们关心的 $R=20/40/60$ 临界线上由这四条边形成。

记   $P_{RR} = \text{第一锥右边} \cap \text{第二锥右边},$
依次类似定义
$P_{RL},\,P_{LR},\,P_{LL}.$

因为 $P$ 位于第一锥边线上，可以写成
$P_{ij} = \lambda_{ij}\boldsymbol e_i.$

直接用二维直线交点公式可得：

$\lambda_{RR} = \dfrac{L\sin(\alpha - 2^\circ) - t\sin 1^\circ}{\sin\alpha} \tag{5}$

$\lambda_{RL} = \dfrac{L(\sin\alpha - \sin2^\circ) + t\sin 1^\circ}{\sin(\alpha + 2^\circ)} \tag{6}$

$\lambda_{LR} = L - \dfrac{t\sin 1^\circ}{\sin(\alpha - 2^\circ)} \tag{7}$

$\lambda_{LL} = \dfrac{L(\sin\alpha - \sin2^\circ) + t\sin 1^\circ}{\sin\alpha} \tag{8}$

所以
$P_{RR} = \lambda_{RR}\boldsymbol e_R,\ P_{RL} = \lambda_{RL}\boldsymbol e_R,\quad P_{LR} = \lambda_{LR}\boldsymbol e_L,\ P_{LL} = \lambda_{LL}\boldsymbol e_L.$

当$\alpha \le 90°$时  ， 最小外接圆由$P_{RL},P_{LR}$作为直径端点，此时$R=\frac{D_A}{2}$

当$90°<\alpha < 92°$时  ， 最小外接圆由$P_{RR},P_{LR},P_{LL}$作为直径端点，在$P_{LR}$处对应夹角 $ \alpha-2°$,$R=\frac{D_B}{2\sin(\alpha-2°)}$

当$\alpha \ge 92°$时  ， 最小外接圆由$P_{RR},P_{LL}$作为直径端点，此时$R=\frac{D_B}{2}$

不同角度时分别

$\lambda_{RL}^2 + \lambda_{LR}^2 - 2\lambda_{RL}\lambda_{LR}\cos2^\circ = (2r)^2 \tag{14}$ 

$\lambda_{RR}^2 + \lambda_{LL}^2 - 2\lambda_{RR}\lambda_{LL}\cos2^\circ = \big[2r\sin(\alpha - 2^\circ)\big]^2 \tag{15}$

 $\lambda_{RR}^2 + \lambda_{LL}^2 - 2\lambda_{RR}\lambda_{LL}\cos2^\circ = (2r)^2 \tag{16}$



这里需要说明为什么只考虑这个头部：

这里有一个简单直白的解释，就是说，我们只要保证第二个检测器的扇形区域在，它绕着它自己的顶点转，往下转得到的四边形区域明显要比哪个小（就像图所示它旋转后的一定会比旋转前的四边形外接圆的R更小）





对于0~500m尾部区域的尾部 $ R \le \dfrac{\sqrt{X^2+Y^2}}{1+\frac{2\arctan\frac{X}{Y}}{\theta}}$   

对于500米到1000米区域的头部，:

$\left[\frac{1000(\sin\alpha-\sin2^\circ)-x\sin1^\circ}{\sin(\alpha+2^\circ)}\right]^2+\left[1000+\frac{x\sin1^\circ}{\sin(\alpha-2^\circ)}\right]^2-2\cos2^\circ\left[\frac{1000(\sin\alpha-\sin2^\circ)-x\sin1^\circ}{\sin(\alpha+2^\circ)}\right]\left[1000+\frac{x\sin1^\circ}{\sin(\alpha-2^\circ)}\right]\ge(2R)^2$

对于

0~500m尾部区域的头部（由上一问推的，等价于长500m的头部区域计算，理论上这里的40m和上一句公式的80m形状相同，直径缩小一倍。也是我猜的）$\left[\frac{500(\sin\alpha-\sin2^\circ)-x\sin1^\circ}{\sin(\alpha+2^\circ)}\right]^2+\left[500+\frac{x\sin1^\circ}{\sin(\alpha-2^\circ)}\right]^2-2\cos2^\circ\left[\frac{500(\sin\alpha-\sin2^\circ)-x\sin1^\circ}{\sin(\alpha+2^\circ)}\right]\left[500+\frac{x\sin1^\circ}{\sin(\alpha-2^\circ)}\right]\ge(2R)^2$

从$\alpha,x$到真实xOy：$ X= 1000\left[\sin(\alpha-1°)-\sin 1°\right] + x \sin \alpha$

$ Y= 1000\left[\cos1°-\cos (\alpha - 1°)\right] - x \sin \alpha$

题型，这里的X,Y参照方式不一样！请务必注意！不要盲目带进去