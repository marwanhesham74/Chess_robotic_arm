import {build} from 'esbuild';
import {rmSync,readFileSync as read,writeFileSync as write, readdirSync, mkdirSync, copyFileSync as cp} from 'node:fs';
const root='dist/app/';
// Clear only the generated asset directory to avoid stale files entering the APK.
rmSync(root,{recursive:true,force:true});
mkdirSync(root,{recursive:true});
const config={bundle:true,write:false,platform:'browser',format:'iife',minify:true,target:['chrome64'],legalComments:'inline',charset:'utf8'};
const js=(await build({...config,entryPoints:['src/app.js'],loader:{'.STL':'binary'}})).outputFiles[0].text;
// Scale rem values in 16px units to respect the WebView minimum font size.
const css=read('src/style.css','utf8').replace(/([0-9]*\.?[0-9]+)rem\b/g,(_,n)=>(Number(n)/16)+'rem');
const deps=readdirSync('licenses').map(n=>n+'\n'+read('licenses/'+n,'utf8')).join('\n\n');
const index=read('src/index.html','utf8');
for(const inline of [false,true]){
 const images={};
 let styles=css;
 for(const file of readdirSync('assets')){
  if(!/\.(png|woff|webp)$/.test(file))continue;
  const [name,ext]=file.split('.');
  let location=file;
  if(inline||ext==='woff')location='data:'+(ext==='woff'?'font/woff':'image/'+ext)+';base64,'+read('assets/'+file).toString('base64');
  else cp('assets/'+file,root+file);
  if(ext==='woff')styles=styles.replaceAll(file,location);
  else images[name]=location;
 }
 const html=index.replace('/*STYLE*/',()=>styles)
  .replace('/*ART*/',()=>('window.ART='+JSON.stringify(images)+';window.LICENSES='+JSON.stringify(deps).replaceAll('<','\\u003c')+';'))
  .replace('/*BUNDLE*/',()=>js.replace(/<\/script/gi,'<\\/script'));
 write(inline?'dist/INNOVATRONICS_Chess.html':root+'index.html',html);
}
