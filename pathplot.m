function pathplot(Dimension, TaskSet,AlgorithmName)
if nargin==0
    Dimension=20;   % the number of waypoints
    TaskSet=1;
end
% path planning task information and parameters
 h=[];
%aa=['-*', '-p' ,'-+', '-d' ,'-s', '->', '-<', '--','-o','-^', '-v'];
OutputName=AlgorithmName;%
[~,AlgorithmNumber]=size(AlgorithmName);
color=[1 0 1;0 1 0;0 0 1;0.5 1 1;1 0 0;];%

for TaskIndex=TaskSet%% 
    
    [TaskInfor, ThreatInfor, ObstacleInfor,  ~ ]=EnvironmentInfor(TaskIndex); %% 
    [Ntask, ~]=size(TaskInfor); %% 
    [NT,~]=size(ThreatInfor); %% 
    [NO,~]=size(ObstacleInfor); %% 
    SizeEn=TaskInfor(1,5); %% 
    %% 
    figure(TaskIndex);  
      for ThreatIndex=1:NT
        r=ThreatInfor(ThreatIndex,3);
        xt=ThreatInfor(ThreatIndex,1);
        yt=ThreatInfor(ThreatIndex,2);
        theta = linspace(0,2*pi);
        x = r*cos(theta) + xt;
        y = r*sin(theta) + yt;
        plot(x,y,'--b');
        hold on
     end
     for ObstacleIndex=1:NO
        r=ObstacleInfor(ObstacleIndex,3)-1;
        xt=ObstacleInfor(ObstacleIndex,1);
        yt=ObstacleInfor(ObstacleIndex,2);
        theta = linspace(0,2*pi);
        x = r*cos(theta) + xt;
        y = r*sin(theta) + yt;
        fill(x, y, 'w', 'EdgeColor', 'r'); % 
        hold on
     end
   
     AlgorithmIndex=1;
     while AlgorithmIndex <= AlgorithmNumber %%
        %figure(AlgorithmIndex);
        FileName=strcat('../results/',char(AlgorithmName(AlgorithmIndex)), 'Prob',int2str(TaskIndex), 'Dim',int2str(Dimension),'Path.txt');
        FindFile=fopen(FileName, 'r');
        Data=fscanf(FindFile,'%50f',[(Dimension+2),inf]); %%
        if isempty(Data)
            AlgorithmName(AlgorithmIndex)=[];
            AlgorithmNumber=AlgorithmNumber-1;
            continue;
        end
        AlgorithmIndex=AlgorithmIndex+1;
     end
    for AlgorithmIndex=1:AlgorithmNumber  
        %figure(AlgorithmIndex);
        FileName=strcat('../results/',char(AlgorithmName(AlgorithmIndex)), 'Prob',int2str(TaskIndex), 'Dim',int2str(Dimension),'Path.txt');
        FindFile=fopen(FileName, 'r');
        Data=fscanf(FindFile,'%50f',[(Dimension+2),inf]); %%
            i=Ntask;  %%
            X=Data(:,(i-1)*2+1)';
            Y=Data(:,i*2)';
            if AlgorithmIndex==10  % MFACODE4, the axis is not transformed 
                %StartPoint=TaskInfor(i, 1:2);
                %TargetPoint=TaskInfor(i, 3:4);
                d=dist(StartPoint, TargetPoint');
                k=1:Dimension;
                if TargetPoint(1)>StartPoint(1)
                     x=k.*(d/(Dimension+1)); % (1, Num_WayPoints)
                else
                     x=-k.*(d/(Dimension+1));
                end
                y=Y';
                Waypoints=[x' y(2:1+Dimension)];
                d=dist(StartPoint, TargetPoint');
                Theta=atan((TargetPoint(2)-StartPoint(2))/(TargetPoint(1)-StartPoint(1)));
                a=[cos(Theta) sin(Theta); -sin(Theta), cos(Theta)];
                for ii=1:Dimension
                    RWaypoints(ii,:)=(a\Waypoints(ii,:)')';
                end
                RWaypoints=RWaypoints+StartPoint;
                Path=[StartPoint; RWaypoints; TargetPoint];  
                X=Path(:,1);
                Y=Path(:,2);
            end
            %aa(AlgorithmIndex*2-1:AlgorithmIndex*2)
      startpoint=[X(1) Y(1)];
      endpoint=[X(end) Y(end)];
      h(AlgorithmIndex)=plot(X,Y,'-o', 'MarkerSize',4,'Color',color(AlgorithmIndex,:));
      hold on;
      legend_labels{AlgorithmIndex} =char(AlgorithmName(AlgorithmIndex));
      plot(startpoint(1),startpoint(2),'o','MarkerFaceColor','k','MarkerEdgeColor','b', 'MarkerSize',6); % plot the start and 
      hold on;
      plot(endpoint(1), endpoint(2),'s','MarkerFaceColor','k','MarkerEdgeColor','b', 'MarkerSize',6); % plot the start and 
      hold on;
      legend(h, legend_labels);
      pause(1);
    end
    xlabel('x');
    ylabel('y');
   xlim([0 SizeEn])
   ylim([0 SizeEn])
   set(gca, 'Layer', 'top');
%    TitleName=strcat('All algorthm dim', int2str(Dimension), 'case',int2str(TaskIndex));
%    title(TitleName);
   FigureName=strcat('../results/','All algorthm dim', int2str(Dimension), 'P',int2str(TaskIndex));
   print(FigureName,'-dpng');
   fclose ('all');
end
end
