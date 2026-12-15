import org.firstinspires.ftc.teamcode.neuronpathing.*;
import com.qualcomm.robotcore.hardware.*;
public class HiveDriveMockTest {
 static int n; static void eq(double x,double y){n++; if(Math.abs(x-y)>1e-9 || !Double.isFinite(x)) throw new AssertionError(x+" != "+y);}
 public static void main(String[] args){
 HardwareMap map=new HardwareMap(); NeuronLocalizer loc=new NeuronLocalizer(map,null,38.5,1.6);
 NeuronDrive d=new NeuronDrive(map,loc,14); DcMotorEx fl=map.get(DcMotorEx.class,"frontLeft"),fr=map.get(DcMotorEx.class,"frontRight"),bl=map.get(DcMotorEx.class,"backLeft"),br=map.get(DcMotorEx.class,"backRight");
 double[] a=NeuronDrive.fieldToRobot(1,0,Math.PI/2);eq(a[0],0);eq(a[1],1);
 a=NeuronDrive.fieldToRobot(1,0,Math.PI);eq(a[0],-1);eq(a[1],0);
 a=NeuronDrive.fieldToRobot(1,0,-Math.PI/2);eq(a[0],0);eq(a[1],-1);
 d.fieldCentric(1,0,0,0);eq(fl.power,-1);eq(fr.power,-1);eq(bl.power,-1);eq(br.power,-1);
 d.aimDrive(0,0,.35,0);eq(fl.power,.35);eq(fr.power,-.35);eq(bl.power,.35);eq(br.power,-.35);
 d.aimDrive(1,1,.35,0);eq(d.lastTurnCommand,-.35); for(DcMotorEx m:new DcMotorEx[]{fl,fr,bl,br}) if(Math.abs(m.power)>1.000000001)throw new AssertionError("limit");
 d.fieldCentric(Double.NaN,0,0,0);eq(fl.power,0);eq(fr.power,0);eq(bl.power,0);eq(br.power,0);
 d.stop();eq(fl.power,0);eq(fr.power,0);eq(bl.power,0);eq(br.power,0);
 System.out.println("PASS: "+n+" mock motor / frame checks, plus 4 bounds checks");
 }
}
