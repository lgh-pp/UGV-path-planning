function [BestPosition,Best_Score,Convergence_curve]=ASCSO(MaximumFEs,SearchAgents_no,InitPos,ModelInfor,TModelInfor,pRepair,TrialNumber,TaskSet)

TaskNumber=TModelInfor.TaskNumber;  
nD=TModelInfor.Num_WayPoints; 
Bound=TModelInfor.Bound;
xmin=Bound(:,1);
xmax=Bound(:,2);
AgentIndex=1;
y=zeros(nD, TaskNumber);  
flag_restart=1;  
TrialIndex=1;
Penalty=3;
n_Oper= 3; 
win=10;
win_size=3*win; 
Experience_Oper=ones(1, n_Oper);  
Prob_Oper=Experience_Oper/(sum(Experience_Oper)+realmin);
 flag_moving=RouletteWheelSelection(Prob_Oper);
NoImprove_counts=zeros(1,n_Oper);
Positions=InitPos;
Convergence_curve=zeros(1,MaximumFEs);
fitness=SingleCostFunction(Positions', TModelInfor, AgentIndex);
[fitness,sorted_indexes]=sort(fitness);
minIndex=(sorted_indexes(1));
BestPosition=Positions(minIndex,:);
SMaximumFEs=ceil(MaximumFEs/TaskNumber);  
Max_iter=SMaximumFEs/SearchAgents_no;
Best_Score=fitness(1);
T=0;
T=T+SearchAgents_no;
Convergence_curve(1:T)=Best_Score;
t=1;
p=[1:360];
%% 
q=0.2;
SolutionWeights=1/(q*SearchAgents_no*sqrt(2*pi))*exp(-0.5*(((1:SearchAgents_no)-1)/(q*SearchAgents_no)).^2);
Probability=SolutionWeights./sum(SolutionWeights);
while T<MaximumFEs
        flag_uniform=[0 flag_moving];
        old_fitx=fitness(1);
        CR= cos(pi/2*(1-t/Max_iter));
        S=2;                                    %%% S is maximum Sensitivity range
        rg=S-((S)*t/(Max_iter));                %%%% guides R
        for i=1:size(Positions,1)
            selected=RouletteWheelSelection(Probability); 
            r=rand*rg;
            R=((2*rg)*rand)-rg;                 %%%%   controls to transtion phases
            RB=randn(1,nD);
            for j=1:size(Positions,2)
                CandidatePosition =Positions(selected,:); 
                if((-1<=R)&&(R<=1))
                    if rand>=CR
                        teta=RouletteWheelSelection(p);
                        Rand_position=abs(rand*BestPosition(j)-Positions(i,j));
                        NewPositions(i,j)=BestPosition(j)-r*Rand_position*cos((teta/360)*2*pi);
                    else
                        w2=(0.6-0.3*(t/Max_iter))*cos(pi/2*rand); 
                        NewPositions(i,j) = CandidatePosition(j)+RB(j)*w2;
                    end
                else
                    NewPositions(i,j)=r*(BestPosition(j)-rand*Positions(i,j));
                end
            end
            NewPositions(i,:)=repair1(NewPositions(i,:)',TModelInfor,pRepair,flag_uniform);
            Newfitness(i)=SingleCostFunction(NewPositions(i,:)', TModelInfor, AgentIndex);
        end
        
        allPositions=[Positions; NewPositions];
        allFitness= [fitness Newfitness];
        % sort
        [allFitness, SortIndex]=sort(allFitness);
        allPositions=allPositions(SortIndex,:);
        Best_Score=allFitness(1);
        t=t+1;
        T=T+SearchAgents_no;
        Convergence_curve(T-SearchAgents_no+1:T)=Best_Score;
        if fitness(1)<=allFitness(1) 
            NoImprove_counts(flag_moving)=NoImprove_counts(flag_moving)+1;
            if NoImprove_counts(flag_moving)<=1/10*win_size 
                Flag=0;
            elseif NoImprove_counts(flag_moving)>1/10*win_size
                Flag=-1;
            end
        else  
            Flag=1;
            NoImprove_counts(flag_moving)=0;
        end
        Positions=allPositions(1:SearchAgents_no,:);
        fitness=allFitness(1:SearchAgents_no);
        if sum(NoImprove_counts,2)>win_size 
            NoImprove_counts=zeros(1,n_Oper);
            Prob_Oper=Experience_Oper/(sum(Experience_Oper)+realmin);
            flag_moving=RouletteWheelSelection(Prob_Oper);
            Experience_Oper=ones(1, n_Oper);
        else
            if Flag==1 
                NoImprove_counts(flag_moving)=0;
                Experience_Oper(flag_moving)=Experience_Oper(flag_moving)+abs((old_fitx-fitness(1)));
                
            elseif Flag==0 
                Experience_Oper(flag_moving)=Experience_Oper(flag_moving)+abs((old_fitx-fitness(1)));
            elseif Flag==-1
                Experience_Oper1=Experience_Oper;
                Experience_Oper1(flag_moving)=0;
                Prob_Oper=Experience_Oper1/(sum(Experience_Oper1)+realmin);
                flag_moving=RouletteWheelSelection(Prob_Oper);
            end
        end
        BestPosition=Positions(1,:);
        Best_Score=fitness(1);
end
  if T>=MaximumFEs
        fitx=SingleCostFunction(BestPosition', TModelInfor,AgentIndex);
        [path, Gbest] = CordinatesRecover(TModelInfor,BestPosition',ModelInfor, AgentIndex); % transfer it to the original coordinate system
        y(:, AgentIndex)=Gbest;
        ModelInfor.y=y;
        Best_Score=fitx; % the total cost of all tasks
        BestPosition=[path(:,1); path(:,2)];   % the best solutions of all tasks
   end
end
