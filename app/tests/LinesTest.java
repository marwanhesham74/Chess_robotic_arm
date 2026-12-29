package com.innovatronics.chess;
import java.util.ArrayList;
public class LinesTest {
    public static void main(String[] args){
        Lines p=new Lines();
        ArrayList<String> out=new ArrayList<>();
        String stream="\n{}\nhello\r\nx\0x\nxx\rxx\n" + "a".repeat(1024)+"\r\n"+"a".repeat(1025)+"\nok\n";
        for(int i=0;i<stream.length();i++){
            String s=p.feed(stream.charAt(i));
            if(s!=null)out.add(s);
        }
        if(out.size()!=4||!out.get(0).equals("{}")||!out.get(1).equals("hello")||
           out.get(2).length()!=1024||!out.get(3).equals("ok"))throw new AssertionError(out);
        System.out.println("PASS native serial line boundaries and recovery");
    }
}
