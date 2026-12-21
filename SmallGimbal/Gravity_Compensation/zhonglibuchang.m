% 从data.csv读取数据 这里改成你的文件名
% readtable这个函数可以读取一个excel表格或者csv文件
% data 是一个 table。你可以用 data.VariableName 或 data{:,i} 访问
data = readtable('Data_10.csv'); 

% 提取数据列 这里要改成你采集到的csv的具体数据对应的列数
% 这里大括号会直接提取成数组，即time，b_data，q_data都是一个数组
time = data{:, 2};      % 第二列：时间 : 表示所有行，2 表示第 2 列。
b_data_raw = data{:, 3}; % 第三列：b_data 这里是大地坐标系下的pitch角度
q_data_raw = data{:, 4}; % 第四列：q_data 这里是电机扭矩

% 这里通过时间筛选参与计算的时间
% time_range 是一个与 time 长度相同的逻辑向量（元素为 true/false）。 这个就简单的判断，呃呃呃跟c语言的逻辑运算一样的，得到一堆0，1
time_range = (time >= 206.51) & (time <= 437.58); % 这里的时间要改成你的实际时间
% 这里是matlab的一个逻辑索引功能，简单来说就是把time_range里为true的那些位置对应的数据提取出来生成一个新的数组，这里time_range要和b_data_raw长度一样长
% 比如x = x(x > 0); 就是筛选所有x中大于0的数
b_data = b_data_raw(time_range);
q_data = q_data_raw(time_range);

% 显示筛选后的数据信息
fprintf('筛选时间范围: 13.7s - 16.1s\n');
fprintf('筛选后数据点数: %d\n', length(b_data));
fprintf('时间范围: %.1f - %.1f s\n', min(time(time_range)), max(time(time_range)));

% 将角度转换为弧度（因为cos函数使用弧度）
% 理论上角度计算都应该用rad的只是从小到大我们用deg习惯了 记住在matlab里三角函数都是用rad的
b_rad = deg2rad(b_data);

% 定义拟合函数
% model 是一个匿名函数的函数句柄。
% 该匿名函数接受两个输入：params 和 b
% 返回值 -params(1) * cos(b + params(2))
% 可以用 model(params, b) 来调用它。

%这里的 params 包含的就是 k与 y 两个参数，params(1) 是 k，params(2) 是 y（弧度）。
% 即我们想要求得的两个参数 MATLAB 中所有用于拟合，优化的工具都是要求待优化的参数必须放在一个向量里。

% @(...)：开始一个匿名函数声明，括号内列出参数名。
% params, b：匿名函数的两个输入参数名。
% -params(1) * cos(b + params(2))：匿名函数的返回表达式（匿名函数只能由一个表达式组成，该表达式的值即为返回值）。

% 定义一个函数 model(params,b)，其功能是：取 params 的第 1 个元素作为 k，第 2 个元素作为 y（弧度），计算 -k * cos(b + y) 并返回。
model = @(params, b) -params(1) * cos(b  + params(2));

% 定义误差函数（最小二乘）
% 最小二乘法的误差公式 是：误差 = Σ(实际值 - 预测值)²
error_func = @(params) sum((q_data - model(params, b_rad)).^2);

% 初始参数猜测 [k, y（弧度）]
% 根据数据范围调整初始猜测
initial_guess = [0.5, 0];

% 使用fminsearch进行优化
options = optimset('Display', 'iter', 'TolX', 1e-6, 'TolFun', 1e-6);
% params_opt = fminsearch(error_func, initial_guess, options); %fminsearch 是无约束、无需导数的优化器，适合小规模问题，但会受初值影响，可能陷入局部极小
params_opt = lsqcurvefit(model, initial_guess, b_rad, q_data);

% 提取拟合参数
k_fit = params_opt(1);
y_fit_rad = params_opt(2);

% 将y转换回角度
y_fit_deg = rad2deg(y_fit_rad);

% 显示结果
fprintf('\n拟合参数：\n');
fprintf('k = %.4f\n', k_fit);
fprintf('y = %.4f°\n', y_fit_deg);

% 计算R²值
q_pred = model(params_opt, b_rad);
SS_res = sum((q_data - q_pred).^2); %残差平方和
SS_tot = sum((q_data - mean(q_data)).^2); %总平方和
R_squared = 1 - (SS_res / SS_tot);
fprintf('R² = %.4f\n', R_squared);

% 绘制原始数据和拟合曲线
figure; %新建一个图窗

% 子图1：拟合曲线
subplot(2,1,1); %把图窗分成 2 行 1 列，激活第 1 个子图区域
b_range = linspace(min(b_data)-5, max(b_data)+5, 100);%在 a 到 b 之间等间距生成 n 个点，常用于绘制平滑曲线。
b_range_rad = deg2rad(b_range);
q_fit = model(params_opt, b_range_rad);

plot(b_data, q_data, 'ro', 'MarkerSize', 6, 'LineWidth', 1.5, 'DisplayName', '原始数据');
hold on; %保留当前图形，允许在同一子图上继续绘图（否则下次 plot 会覆盖）。
plot(b_range, q_fit, 'b-', 'LineWidth', 2, 'DisplayName', '拟合曲线');
xlabel('b (度)');%轴标签
ylabel('q');
legend;
title('q + k*cos(b+y) = 0 的拟合结果');
grid on;

% 子图2：时间序列
subplot(2,1,2);
time_filtered = time(time_range);
plot(time_filtered, q_data, 'ro-', 'MarkerSize', 4, 'LineWidth', 1, 'DisplayName', 'q数据');
hold on;
plot(time_filtered, q_pred, 'bx-', 'MarkerSize', 4, 'LineWidth', 1, 'DisplayName', '拟合值');
xlabel('时间 (s)');
ylabel('q');
legend;
title('时间序列数据');
grid on;

% 残差分析
figure;
residuals = q_data - q_pred;
subplot(1,2,1);
plot(b_data, residuals, 'bo', 'MarkerSize', 6, 'LineWidth', 1.5);
hold on;
plot([min(b_data) max(b_data)], [0 0], 'r--', 'LineWidth', 1.5);
xlabel('b (度)');
ylabel('残差');
title('残差 vs b');
grid on;

subplot(1,2,2);
plot(time_filtered, residuals, 'bo', 'MarkerSize', 6, 'LineWidth', 1.5);
hold on;
plot([min(time_filtered) max(time_filtered)], [0 0], 'r--', 'LineWidth', 1.5);
xlabel('时间 (s)');
ylabel('残差');
title('残差 vs 时间');
grid on;

% 显示拟合方程
fprintf('\n拟合方程: q = %.4f * cos(b + %.4f°)\n', -k_fit, y_fit_deg);





% % 定义新数据
% b_data = [-20, -10, -12, 11, 7]';
% q_data = [0.1, 0.4, 0.3, 0.25, 0.2]';
% 
% % 将角度转换为弧度（因为cos函数使用弧度）
% b_rad = deg2rad(b_data);
% 
% % 定义拟合函数
% model = @(params, b) -params(1) * cos(b + params(2));
% 
% % 定义误差函数（最小二乘）
% error_func = @(params) sum((q_data - model(params, b_rad)).^2);
% 
% % 初始参数猜测 [k, y（弧度）]
% % 根据数据范围调整初始猜测
% initial_guess = [0.5, 0];
% 
% % 使用fminsearch进行优化
% options = optimset('Display', 'iter', 'TolX', 1e-6, 'TolFun', 1e-6);
% params_opt = fminsearch(error_func, initial_guess, options);
% 
% % 提取拟合参数
% k_fit = params_opt(1);
% y_fit_rad = params_opt(2);
% 
% % 将y转换回角度
% y_fit_deg = rad2deg(y_fit_rad);
% 
% % 显示结果
% fprintf('拟合参数：\n');
% fprintf('k = %.4f\n', k_fit);
% fprintf('y = %.4f°\n', y_fit_deg);
% 
% % 计算R²值
% q_pred = model(params_opt, b_rad);
% SS_res = sum((q_data - q_pred).^2);
% SS_tot = sum((q_data - mean(q_data)).^2);
% R_squared = 1 - (SS_res / SS_tot);
% fprintf('R² = %.4f\n', R_squared);
% 
% % 绘制拟合曲线和原始数据
% b_range = linspace(min(b_data)-5, max(b_data)+5, 100);
% b_range_rad = deg2rad(b_range);
% q_fit = model(params_opt, b_range_rad);
% 
% figure;
% plot(b_data, q_data, 'ro', 'MarkerSize', 8, 'LineWidth', 2, 'DisplayName', '原始数据');
% hold on;
% plot(b_range, q_fit, 'b-', 'LineWidth', 2, 'DisplayName', '拟合曲线');
% xlabel('b (度)');
% ylabel('q');
% legend;
% title('q + k*cos(b+y) = 0 的拟合结果');
% grid on;
% 
% % 添加残差分析
% figure;
% residuals = q_data - q_pred;
% plot(b_data, residuals, 'bo', 'MarkerSize', 8, 'LineWidth', 2);
% hold on;
% plot([min(b_data) max(b_data)], [0 0], 'r--', 'LineWidth', 1.5);
% xlabel('b (度)');
% ylabel('残差');
% title('残差分析');
% grid on;