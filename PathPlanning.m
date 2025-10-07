function PathPlanning(SwarmSize,DimensionSet, TaskSet,AlgorithmName,TrialTimes)
if nargin==0
    DimensionSet=20;   % the number of waypoints
    TaskSet=2;
end
if DimensionSet==20
   MaximumFEs=50000;   % the number of waypoints
end
if DimensionSet==30
   MaximumFEs=75000;   % the number of waypoints
end
if DimensionSet==40
   MaximumFEs=100000;   % the number of waypoints
end
[~,AlgorithmNumber]=size(AlgorithmName);
% algorithm parameters 
AgentIndex=1;
pRepair=1;  % probability of repair 
flag_uniform=0;
TimeUsed=zeros(1, TrialTimes);

for Dimension=[DimensionSet]  % the number of waypoints 
       
file_result=strcat('../results/', 'Size',int2str(SwarmSize),'Dim',int2str(Dimension),'Result.txt'); % record results 
find_file_result=fopen(file_result,'a+'); 

for TaskIndex=[TaskSet]  %1:12
    [TaskInfor, ThreatInfor, ObstacleInfor, MovingObstacleInfor]=EnvironmentInfor(TaskIndex);
    ModelInfor=ModelSetup(TaskInfor, ThreatInfor, ObstacleInfor,MovingObstacleInfor, Dimension); 
    TaskNumber=ModelInfor.TaskNumber;
    Penalty=3;
    % Initialise positions
    BestPathAndCost=zeros(Dimension*TaskNumber+TaskNumber+1, TrialTimes);
    
    for AlgorithmIndex=1:AlgorithmNumber  %
        ConvergenceData=zeros(TrialTimes,MaximumFEs);  %record the convergence data for each run 
        file_convergence_data=strcat('../results/', char(AlgorithmName(AlgorithmIndex)),'Prob',int2str(TaskIndex),'Dim',int2str(Dimension),'Data.txt'); %record the convergence data 记录收敛数据
        find_file_convergence_data=fopen(file_convergence_data,'w');
        file_eachTrialResult_data=strcat('../results/',char(AlgorithmName(AlgorithmIndex)),'Prob',int2str(TaskIndex),'Dim',int2str(Dimension),'Result.txt'); %record the best position and fitness values found by each trial 记录每一次最优位置和最优适应度值
        find_file_eachTrialResult_data=fopen( file_eachTrialResult_data,'w');
        file_bestpath=strcat('../results/',char(AlgorithmName(AlgorithmIndex)), 'Prob',int2str(TaskIndex), 'Dim',int2str(Dimension),'Path.txt'); % record the best path among all the trials by all algorithms 记录最优路径所有算法
        find_file_bestpath=fopen(file_bestpath,'w');
        Algorithm=str2func(char(AlgorithmName(AlgorithmIndex)));
        
        for TrialIndex=1:TrialTimes %%
            TimeStart=tic; % record the running time
            TModelInfor=CordinateTransformation(ModelInfor, 1);%%
            Bound=TModelInfor.Bound;
            InitPos=Bound(:,1)+rand(Dimension,SwarmSize).*(Bound(:,2)-Bound(:,1));
            InitPos=repair(InitPos,TModelInfor, pRepair); 
            [Gbest, GbestValue, GbestHistory]=feval(Algorithm, MaximumFEs, SwarmSize, InitPos, ModelInfor,TModelInfor,pRepair,TrialIndex,TaskSet);
            BestPathAndCost(1, TrialIndex)=GbestValue; 
            BestPathAndCost(2:(Dimension+2)*TaskNumber*2+1, TrialIndex)= Gbest;
            ConvergenceData(TrialIndex,:)=GbestHistory;
            TimeUsed(TrialIndex)=toc(TimeStart);
        end

        %% 可行计算
        A=sum(BestPathAndCost(1,:)<=Penalty,1);
        FeasibleCostIndex=find(A==TaskNumber);
        FeasibleCost=BestPathAndCost(1, FeasibleCostIndex);
        STrialTimes=length(FeasibleCostIndex);
        SuccessfulRate=STrialTimes/TrialTimes;
        MeanOfFeasible=mean(FeasibleCost);
        StdOfFeasible=std(FeasibleCost);

        FeasibleBestPathAndCost=BestPathAndCost(:,FeasibleCostIndex);

        %%
        AverageTime=mean(TimeUsed)/SuccessfulRate; 
        StdTime=std(TimeUsed);

        MeanOfBestCost=mean(BestPathAndCost(1,:)); 
        StdOfBestCost=std(BestPathAndCost(1,:));
        MaxOfBestCost=max(FeasibleBestPathAndCost(1,:));

        [MinOfBestCost, BestIndex]=min(FeasibleBestPathAndCost(1,:)); 
        BBestPath=FeasibleBestPathAndCost(2:(Dimension+2)*TaskNumber*2+1, BestIndex);  
        
        
        MedianOfBestCost=median(BestPathAndCost(1,:));
        AverageConvergenceData=sum(ConvergenceData(:,1:end),1)/TrialTimes; % for the convergence graph
        
        fprintf('%i  %s  %.2f  %.2f  %.2f  %.2f  %.2f  %.2f  %.2f  %.2f  %.2f  %.2f\r\n', TaskIndex, char(AlgorithmName(AlgorithmIndex)), SuccessfulRate, MinOfBestCost, MaxOfBestCost, MedianOfBestCost, MeanOfBestCost, StdOfBestCost, MeanOfFeasible, StdOfFeasible, AverageTime, StdTime);
        fprintf(find_file_result, '%i  %s  %.4f  %.4f  %.4f  %.4f  %.4f  %.4f  %.4f %.4f  %.4f  %.4f\r\n', TaskIndex, char(AlgorithmName(AlgorithmIndex)), SuccessfulRate, MinOfBestCost, MaxOfBestCost, MedianOfBestCost, MeanOfBestCost, StdOfBestCost, MeanOfFeasible, StdOfFeasible, AverageTime, StdTime);
        fprintf(find_file_bestpath, '%.4f\t', BBestPath);
        fprintf(find_file_convergence_data, '%12.4e', AverageConvergenceData); %record the convergence data
        fprintf(find_file_eachTrialResult_data, '%12.4e', BestPathAndCost);
        fclose(find_file_convergence_data);
        fclose(find_file_eachTrialResult_data);
        fclose(find_file_bestpath);
    end
end
end
fclose ('all');
end
 