mode=5;
if(mode==1)
    %% 参数设置
    periods = 10;                   % 10个时间周期
    imu_periodic = 10;              % 每个周期的IMU数据量(Bytes)
    uwb_fragments = [68*ones(1,8), 0,0]; % UWB分片数据量
    
    %% 创建堆积条形图数据
    data = [imu_periodic*ones(periods,1), uwb_fragments']; % 组合数据矩阵
    
    %% 绘图
    figure('Position', [100 100 800 400])
    h = bar(1:periods, data, 'stacked', 'BarWidth', 0.8);
    
    %% 图形美化
    % 颜色设置
    colormap([0.2 0.6 0.8; 0.9 0.4 0.1]) % IMU蓝/UWB橙
    
    % 坐标轴标签
    xticks(1:periods)
    xticklabels(arrayfun(@(n)sprintf('%d-%dms',10*(n-1),10*n),1:periods,'Uni',0))
    xlabel('Time Slots')
    ylabel('Data Volume (Bytes)')
    
    % 添加数值标签
    for i = 1:periods
        text(i, 5,  sprintf('IMU\n%dB', imu_periodic),...
            'HorizontalAlignment','center','Color','w')
        if i <= 8
            text(i, imu_periodic+34, sprintf('UWB\n%dB',uwb_fragments(i)),...
                'HorizontalAlignment','center','Color','w')
        end
    end
    
    % 添加关键注释
    text(4, 90, 'UWB数据分8次发送',...
        'HorizontalAlignment','center','BackgroundColor','w')
    text(9.5, 15, 'IMU独占时段',...
        'HorizontalAlignment','center','BackgroundColor','w')
    
    % 图例和标题
    legend({'IMU Data','UWB Fragment'}, 'Location','northwest')
    title('Communication Frame Structure (100ms Cycle)')
    grid on
elseif(mode==2)
%% 参数设置
periods = 10;                   % 10个时间周期
imu_periodic = 10;              % 每个周期的IMU数据量(Bytes)
uwb_fragments = [68*ones(1,8), 0,0]; % UWB分片数据量

%% 创建水平堆积条形图
figure('Position', [100 100 900 500])
h = barh(1:periods, [imu_periodic*ones(periods,1), uwb_fragments'],...
    'stacked', 'BarWidth', 0.8);

%% 图形美化
% 颜色设置
h(1).FaceColor = [0.2 0.6 0.8];  % IMU蓝色
h(2).FaceColor = [0.9 0.4 0.1];  % UWB橙色

% 坐标轴标签
yticks(1:periods)
yticklabels(arrayfun(@(n)sprintf('%d-%dms',10*(n-1),10*n),1:periods,'Uni',0))
ylabel('Time Slots')
xlabel('Data Volume (Bytes)')
set(gca, 'XGrid', 'on', 'YGrid', 'off')

% 添加数值标签
for i = 1:periods
    text(5, i,  sprintf('IMU\n%dB', imu_periodic),...
        'HorizontalAlignment','center','Color','w',...
        'VerticalAlignment','middle')
    if i <= 8
        text(imu_periodic+34, i, sprintf('UWB\n%dB',uwb_fragments(i)),...
            'HorizontalAlignment','center','Color','w',...
            'VerticalAlignment','middle')
    end
end

% 添加关键注释
text(80, 4, 'UWB数据分8次发送',...
    'HorizontalAlignment','center','BackgroundColor','w',...
    'EdgeColor','k')
text(25, 9.5, 'IMU独占时段',...
    'HorizontalAlignment','center','BackgroundColor','w',...
    'EdgeColor','k')

% 图例和标题
legend({'IMU Data','UWB Fragment'}, 'Location','southeast')
title('Communication Frame Structure (100ms Cycle)')

% 设置坐标轴范围
xlim([0 115])
elseif(mode==3)
    %% 参数计算
baudrate = 115200;             % 波特率 (bits/s)
byte_per_period = [78*ones(1,8), 10,10]; % 每个周期传输字节数
periods = numel(byte_per_period);        % 总周期数
bit_time = 1/(baudrate/10);    % 每字节时间(s)（含起始/停止位）

%% 计算时间线
start_times = (0:periods-1)*10;          % 每个周期起始时间(ms)
tx_times = byte_per_period*bit_time*1000;% 每个周期实际传输时间(ms)
idle_times = 10 - tx_times;              % 每个周期空闲时间(ms)

%% 创建时间轴条形图
figure('Position', [100 100 1200 300])
hold on

% 绘制传输时段
for i = 1:periods
    % 传输时段
    rectangle('Position', [start_times(i), 0.3, tx_times(i), 0.4],...
              'FaceColor', [0.9 0.4 0.1*(i<=8)+0.2*(i>8)],... % 动态颜色
              'EdgeColor','none')
    % 标注数据量
    text(start_times(i)+tx_times(i)/2, 0.5,...
        sprintf('%dB\n%.1fms',byte_per_period(i),tx_times(i)),...
        'HorizontalAlignment','center','FontSize',8)
end

% 绘制周期分隔线
for t = 0:10:100
    plot([t t], [0 1], '--', 'Color', [0.5 0.5 0.5], 'LineWidth',0.5)
end

%% 图形美化
xlim([0 100])
ylim([0 1])
set(gca,'YTick',[], 'XGrid','on', 'GridAlpha',0.3)
xlabel('Time (ms)')
title(sprintf('UWB+IMU 通信时序 (总利用率 %.1f%%)',...
      sum(tx_times)/100*100))

%% 添加图例
legend_labels = {'IMU+UWB传输时段','IMU单独传输时段'};
legend(legend_labels, 'Location','northwest','Box','off')
elseif (mode==4)
    %% 参数设置
periods = 10;                   % 10个时间周期
imu_periodic = 22;              % IMU数据量(Bytes/周期)
uwb_fragments = [68*ones(1,8), 0,0]; % UWB分片数据量

%% 创建水平堆积条形图
figure('Position', [100 100 900 500])
h = barh(1:periods, [imu_periodic*ones(periods,1), uwb_fragments'],...
    'stacked', 'BarWidth', 0.8);

%% 图形美化
% 颜色设置
h(1).FaceColor = [0.2 0.6 0.8];  % IMU蓝色
h(2).FaceColor = [0.9 0.4 0.1];  % UWB橙色

% 坐标轴设置
yticks(1:periods)
yticklabels(arrayfun(@(n)sprintf('%d-%dms',10*(n-1),10*n),1:periods,'Uni',0))
ylabel('Time Slots')
xlabel('Data Volume (Bytes)')
set(gca, 'XGrid', 'on', 'YGrid', 'off')

% 扩展横坐标范围并标注115
xlim([0 115])
xticks([0:10:100 115])  % 显示关键刻度
xticklabels([arrayfun(@num2str,0:10:100,'Uni',0) {'115'}]) 

%% 数据标签调整
for i = 1:periods
    text(5, i,  sprintf('IMU\n%dB', imu_periodic),...
        'HorizontalAlignment','center','Color','w','VerticalAlignment','middle')
    if i <= 8
        text(78, i, sprintf('UWB\n%dB',uwb_fragments(i)),... % 调整到总长度位置
            'HorizontalAlignment','right','Color','w','VerticalAlignment','middle')
    end
end

%% 新增波特率参考线
hold on
plot([115200/10/1000*100 115200/10/1000*100], ylim, '--',... % 理论最大传输量
    'Color',[0.4 0.4 0.4], 'LineWidth',1.5)
text(115200/10/1000*100+2, 5, '波特率极限: 115.2KB/s',...
    'Rotation',90,'VerticalAlignment','bottom')

%% 关键注释优化
text(95, 4, 'UWB分片传输(8个周期)',...
    'HorizontalAlignment','left','BackgroundColor','w','EdgeColor','k')
text(95, 9.5, 'IMU独占传输',...
    'HorizontalAlignment','left','BackgroundColor','w','EdgeColor','k')

% 图例和标题
legend({'IMU Data','UWB Fragment'}, 'Location','southeast')
title('通信帧结构可视化 (100ms周期，扩展坐标轴)')
elseif (mode==5)
    %% 参数设置
periods = 10;                   % 10个时间周期
imu_periodic = 22;              % 每个周期的IMU数据量(Bytes)
uwb_fragments = [68*ones(1,8), 0,0]; % UWB分片数据量
baud_limit = 115200/10/1000*100; % 波特率理论极限值

%% 创建垂直堆积条形图
figure('Position', [100 100 900 500])
h = bar(1:periods, [imu_periodic*ones(periods,1), uwb_fragments'],...
    'stacked', 'BarWidth', 0.8);

%% 图形美化
% 颜色设置
h(1).FaceColor = [0.2 0.6 0.8];  % IMU蓝色
h(2).FaceColor = [0.9 0.4 0.1];  % UWB橙色

% 坐标轴设置
xticks(1:periods)
xticklabels(arrayfun(@(n)sprintf('%d-%dms',10*(n-1),10*n),1:periods,'Uni',0))
xlabel('Time Slots')
ylabel('Data Volume (Bytes)')

% 扩展纵坐标范围并标注115
ylim([0 115])
yticks([0:20:100 115])  % 显示关键刻度
yticklabels([arrayfun(@num2str,0:20:100,'Uni',0) {'115'}])

%% 数据标签调整
for i = 1:periods
    text(i, 5,  sprintf('IMU\n%dB', imu_periodic),...
        'HorizontalAlignment','center','Color','w','VerticalAlignment','bottom')
    if i <= 8
        text(i, 78, sprintf('UWB\n%dB',uwb_fragments(i)),...
            'HorizontalAlignment','center','Color','w','VerticalAlignment','top')
    end
end

%% 新增波特率参考线
hold on
plot(xlim, [baud_limit baud_limit], '--',... % 理论最大传输量
    'Color',[0.4 0.4 0.4], 'LineWidth',1.5)
text(5, baud_limit/10-2, '波特率极限: 115.2B/10ms',...
    'HorizontalAlignment','left','BackgroundColor','w')

%% 关键注释优化
text(4, 100, 'UWB分片传输(8个IMU周期)',...
    'HorizontalAlignment','center','BackgroundColor','w','EdgeColor','k')
text(9.5, 30, 'IMU独占传输(2个IMU周期)',...
    'HorizontalAlignment','center','BackgroundColor','w','EdgeColor','k')

% 图例和标题
legend({'IMU Packet','UWB Fragment'}, 'Location','northwest')
title('串口播发帧结构')
grid on
end