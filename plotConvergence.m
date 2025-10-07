function plotConvergence(TaskIndex,Dimension,AlgorithmName)

%     Dimension=20;   % the number of waypoints
%     TaskIndex=1;
if Dimension==20
  SizeEn=50001;  
elseif Dimension==30
SizeEn=75000;
elseif Dimension==40
SizeEn=100001;
end
[~,AlgorithmNumber]=size(AlgorithmName);
% TaskIndex=1;
% Dimension=20;
  TaskNumber=TaskIndex+6;
  h=[];
for AlgorithmIndex=1:AlgorithmNumber  %
figure(TaskNumber); 
        FileName=strcat('../results/', char(AlgorithmName(AlgorithmIndex)),'Prob',int2str(TaskIndex),'Dim',int2str(Dimension),'Data.txt');
        FindFile=fopen(FileName, 'r');
        Data=fscanf(FindFile,'%50f',[1,inf]); 
% data=load('../results/', char(AlgorithmName(AlgorithmIndex)),'Prob',int2str(TaskIndex),'Dim',int2str(Dimension),'Data.txt');
% x=Data(:,1);
% y=Data(:,2);
% plot(x,y,'r–;');
 color=[1 0 0;0 1 0;0 0 1;0.5 1 1;1 0.5 1; 0 0 0.5; 0.5 0 0;0 0.5 0;1 0.5 0.5; 0.5 1 0.5;0.5 0.5 1;1 1 0;0 1 1;1 0 1];%颜色取值
 h(AlgorithmIndex)=semilogy(Data,'linewidth',1.5,'Color',color(AlgorithmIndex,:));
 hold on
 legend_labels{AlgorithmIndex} =char(AlgorithmName(AlgorithmIndex));
 legend(h, legend_labels);
 pause(1);
end
xlim([0 SizeEn])
ylim([0 SizeEn])
end