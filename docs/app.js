'use strict';
const $=id=>document.getElementById(id);
const el=(tag,cls,text)=>{const n=document.createElement(tag);if(cls)n.className=cls;if(text!==undefined)n.textContent=String(text);return n};
let scenario='success', index=0;
function render(){
 const data=window.LAB_DATA[scenario],events=data.events,e=events[index],last=events[events.length-1];
 const metrics=$('metrics');metrics.replaceChildren();
 for(const [label,value,detail] of [['Planner','A*','actual CLI'],['Event',index+1,'of '+events.length],['Battery',e.battery_remaining,'synthetic units'],['Status',last.event==='route_completed'?'Complete':'Fault','final trace']]){
  const card=el('div','metric');card.append(el('small','',label),el('strong','',value),el('span','',detail));metrics.append(card);
 }
 const map=$('map');map.replaceChildren();map.style.gridTemplateColumns='repeat('+data.grid[0].length+',minmax(0,1fr))';
 const visited=new Set(events.slice(0,index+1).map(x=>x.row+','+x.col));
 for(let row=0;row<data.grid.length;row++)for(let col=0;col<data.grid[row].length;col++){
  const node=el('div','cell');const key=row+','+col;
  if(data.grid[row][col]==='#')node.classList.add('wall');
  else if(visited.has(key))node.classList.add('visited');
  if(row===data.goal[0]&&col===data.goal[1])node.classList.add('goal');
  if(row===e.row&&col===e.col)node.classList.add('robot');
  map.append(node);
 }
 map.setAttribute('aria-label','Robot row '+e.row+', column '+e.col+'. '+e.event+'. Goal '+data.goal.join(', '));
 $('timeline').max=events.length-1;$('timeline').value=index;
 $('current').textContent='event: '+e.event+'\ntick: '+e.tick+' · position: ('+e.row+', '+e.col+')\nbattery: '+e.battery_remaining+' / '+data.capacity;
 const list=$('events');list.replaceChildren();for(const [i,x] of events.entries()){const item=el('div','event'+(i===index?' active':''),'#'+String(i).padStart(2,'0')+' '+x.event+'  ['+x.row+','+x.col+']');list.append(item);}
 const active=list.querySelector('.active');if(active)list.scrollTop=Math.max(0,active.offsetTop-list.offsetTop-list.clientHeight/2);
 $('prev').disabled=index===0;$('next').disabled=index===events.length-1;
}
function choose(next){scenario=next;index=0;$('success').setAttribute('aria-pressed',String(next==='success'));$('fault').setAttribute('aria-pressed',String(next==='fault'));render();}
$('success').onclick=()=>choose('success');$('fault').onclick=()=>choose('fault');
$('timeline').oninput=e=>{index=Number(e.target.value);render();};
$('prev').onclick=()=>{index=Math.max(0,index-1);render();};
$('next').onclick=()=>{index=Math.min(window.LAB_DATA[scenario].events.length-1,index+1);render();};
$('end').onclick=()=>{index=window.LAB_DATA[scenario].events.length-1;render();};
render();
