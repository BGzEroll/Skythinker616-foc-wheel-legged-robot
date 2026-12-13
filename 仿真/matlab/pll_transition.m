function P=pll_transition(bandwidth,dt)
% 精确推进 [PLL速度, 原始角-估计角, 区间平均角速度]，近似连续采样。
P=expm([0 bandwidth^2 0;-1 -2*bandwidth 1;0 0 0]*dt);
end
