const $ = s => document.querySelector(s)
const mic = $('#mic'), hint = $('#hint'), input = $('input'), log = $('#log')
const slots = [130,270,410,550]
const names = {BLUE:'파랑', RED:'빨강'}
let held = null, x = 340, locked = false, recorder
const idle = '마이크를 눌러 말하세요'
for(const [i,pos] of slots.entries()){
  const colors = i%2 ? ['#ffa294','#c62e40','red'] : ['#8abfff','#134abc','blue']
  $('#blocks').insertAdjacentHTML('beforeend',`<ellipse cx="${pos}" cy="254" rx="46" ry="7" fill="#263952" opacity=".26"/>
  <use id="box${i}" href="#cube" transform="translate(${pos} 198)" style="--top:${colors[0]};--side:${colors[1]};--face:url(#${colors[2]})"/>`)
}
function lock(value){
  locked=value
  document.querySelectorAll('button:not(#clear),input').forEach(el=>el.disabled=value)
  $('#drop').disabled=value || held===null
}
function animate(ms,draw){
  return new Promise(done=>{
    const start=performance.now()
    function frame(now){
      const t=Math.min(1,Math.max(0,(now-start)/ms))
      draw(t*t*(3-2*t))
      if(t<1) requestAnimationFrame(frame)
      else done()
    }
    requestAnimationFrame(frame)
  })
}
function move(target){
  const from=x
  return animate(450,t=>{
    x=from+(target-from)*t
    $('#arm').setAttribute('transform',`translate(${x} 0)`)
  })
}
function vertical(down,carry){
  return animate(370,t=>{
    const dy=68*(down?t:1-t)
    $('#rod').setAttribute('height',21+dy)
    $('#hand').setAttribute('transform',`translate(0 ${78+dy})`)
    if(carry) $('#box'+held).setAttribute('transform',`translate(${x} ${130+dy})`)
  })
}
function grip(close){
  return animate(160,t=>{
    const shift=5*(close?t:1-t)
    $('#left').setAttribute('transform',`translate(${shift})`)
    $('#right').setAttribute('transform',`translate(${-shift})`)
  })
}
async function drop(){
  if(held!==null){
    await vertical(true,true)
    await grip(false)
    held=null
    await vertical(false,false)
  }
  await move(340)
  $('#state').textContent='대기 중'
}
async function pick(color){
  const target=color==='BLUE'?0:1
  if(held===target) return
  $('#state').textContent='이동 중'
  if(held!==null) await drop()
  $('#state').textContent='이동 중'
  await move(slots[target])
  await vertical(true,false)
  await grip(true)
  held=target
  await vertical(false,true)
  $('#state').textContent=names[color]+' 1개 들고 있음'
}
function record(text,result,normalized){
  const row=document.createElement('div')
  row.className='row'
  const time=document.createElement('time'), label=document.createElement('div'), detail=document.createElement('em')
  time.textContent=new Date().toTimeString().slice(0,8)
  label.textContent=text
  if(normalized && normalized!==text){
    const note=document.createElement('small')
    note.textContent='→ '+normalized
    label.append(note)
  }
  detail.textContent=result
  row.append(time,label,detail)
  log.prepend(row)
  if(log.children.length>100)log.lastChild.remove()
  log.scrollTop=0
  $('h2 small').textContent=log.children.length
}
async function send(body){
  if(locked)return
  lock(true)
  const audio=typeof body!=='string'
  hint.textContent=audio?'음성을 인식하고 있습니다…':'명령 확인 중…'
  try{
    const response=await fetch(audio?'/audio':'/command',{method:'POST',headers:{'X-Factory':'web'},body})
    const data=await response.json()
    const text=data.text || (audio?'음성 입력':body)
    if(data.status==='DROP'){
      const message=held===null?'들고 있는 블록이 없습니다.':'내려놓기 완료'
      await drop()
      record(text,message)
      hint.textContent=message
      return
    }
    if(data.status==='ACCEPTED' && data.receipt){
      const {color,quantity,calls}=data.receipt
      const message=names[color]+' '+quantity+'개 · 모의 접수 '+calls+'회'
      record(text,message,data.normalized)
      hint.textContent=message
      await pick(color)
    }else{
      hint.textContent=data.reason
      record(text,data.reason,data.normalized)
    }
  }catch{
    hint.textContent='서버 연결을 확인해 주세요.'
  }finally{lock(false)}
}
$('form').onsubmit=e=>{
  e.preventDefault()
  if(input.value.trim()&&!locked){send(input.value.trim()); input.value=''}
}
document.querySelectorAll('.quick').forEach(el=>el.onclick=()=>send(el.id==='drop'?'내려놔':el.textContent))
$('#clear').onclick=()=>{log.replaceChildren();$('h2 small').textContent=0}
$('#reset').onclick=async()=>{lock(true);await drop();hint.textContent=idle;lock(false)}
mic.onclick=async()=>{
  if(recorder?.state==='recording'){recorder.stop();return}
  if(locked)return
  lock(true)
  hint.textContent='마이크 권한을 허용해 주세요.'
  let stream
  try{
    stream=await navigator.mediaDevices.getUserMedia({audio:true})
    recorder=new MediaRecorder(stream)
    const chunks=[]
    recorder.ondataavailable=e=>chunks.push(e.data)
    const timer=setTimeout(()=>{if(recorder.state==='recording')recorder.stop()},8000)
    recorder.onstop=()=>{
      clearTimeout(timer)
      stream.getTracks().forEach(track=>track.stop())
      mic.classList.remove('on')
      mic.setAttribute('aria-label','녹음 시작')
      lock(false)
      send(new Blob(chunks,{type:recorder.mimeType}))
    }
    recorder.start()
    mic.disabled=false
    mic.classList.add('on')
    mic.setAttribute('aria-label','녹음 종료')
    hint.textContent='듣는 중 · 다시 누르면 전송 (최대 8초)'
  }catch{
    stream?.getTracks().forEach(track=>track.stop())
    lock(false)
    hint.textContent='마이크 권한과 연결을 확인해 주세요.'
  }
}
