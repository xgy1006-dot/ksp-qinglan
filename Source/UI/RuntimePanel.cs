using System;
using QingLan.Transfers;
namespace QingLan
{
    public sealed partial class FlightPanel
    {
        void DrawRuntime(FlightSnapshot f){
            string state=f.State==RunState.Paused?"暂停":f.State==RunState.Completed?"完成":
                f.State==RunState.Failed?"失败":f.State==RunState.Stopped?"已停止":f.State==RunState.Waiting?"待确认":"执行中";
            Label(15,49,425,28,f.Plan+"   /   "+f.Index+" / "+f.Total+"   "+f.Step+"   "+state,16,Aqua);
            Label(15,84,425,28,f.Status,15,f.Active||f.State==RunState.Completed?Pale:Amber);
            Label(15,120,425,24,string.Format("累计 Δv {0:F2} m/s",f.Cost)+(f.Budget>0?"    接管可用 "+f.Budget.ToString("F1")+" m/s":""),15,Aqua);
            if(f.Active&&f.WarpRate>1&&f.CoastSeconds>0){
                double seconds=f.CoastSeconds/f.WarpRate;
                Label(15,151,425,24,string.Format("实际 {0:0.##}×    按当前倍率约 {1:0} 分 {2:00} 秒",f.WarpRate,
                    System.Math.Floor(seconds/60),System.Math.Floor(seconds%60)),14,Aqua);
            }else Label(15,151,425,24,string.Format("油门 {0:P2}     推力 {1:F2} kN",f.Throttle,f.Thrust),14,Pale);
            Box(15,187,426,1,Surface);
            for(int i=0;i<f.Rows.Count&&i<8;i++)Label(15,196+i*31,425,27,f.Rows[i],14,i==0?Aqua:Pale);
            if(f.Active){
                if(f.Confirm!=null&&Key(15,456,426,36,f.Confirm,true))Confirm();
                if(f.Alternative!=null&&Key(15,456,426,36,f.Alternative))director.Command("back");
                if(f.Confirm==null&&f.Alternative==null)Label(15,461,426,29,"请勿切换飞船、读档或切换控制点。",14,Amber);
                if(Key(15,516,426,38,"停止并交还控制   X / F8",true))Abort();
            }else if(Key(15,516,426,38,"返回规划页",true)){
                runtime=false;terminal=null;afterLaunch=null;ClearPlans(f.Status);
            }
        }
    }
}
