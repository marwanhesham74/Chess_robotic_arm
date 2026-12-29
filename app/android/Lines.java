package com.innovatronics.chess;

/** ASCII JSON lines. A corrupt line is discarded up to and including the next LF. */
public final class Lines {
    private final StringBuilder line=new StringBuilder();
    private boolean corrupt,cr;
    public String feed(int ch){
        if(ch==10){
            String msg=corrupt||line.length()==0?null:line.toString();
            line.setLength(0);corrupt=false;cr=false;
            return msg;
        }
        if(cr)corrupt=true;
        if(ch==13)cr=true;
        else if(ch<32||ch>126||line.length()>=1024)corrupt=true;
        else if(!corrupt)line.append((char)ch);
        return null;
    }
}
