"""Ephemeral Codex app-server sessions. No shell or retrieval in the policy."""
import subprocess as sp, tempfile, os, signal, json, time, queue, threading, base64
from pathlib import Path
MODEL="gpt-6.3-astra"
EFFORT="medium"
class Model:
    def __init__(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.n=0
        self.q=queue.Queue()
        self.proc=sp.Popen(['codex','app-server','--stdio','-c','features.shell_tool=false',
                            '-c','features.multi_agent=false','-c','features.memories=false','-c','web_search="disabled"'],
            cwd=self.tmp.name,stdin=sp.PIPE,stdout=sp.PIPE,stderr=sp.DEVNULL,
            text=True,start_new_session=True)
        def reader():
            for line in self.proc.stdout:
                self.q.put(json.loads(line))
            self.q.put(None)
        threading.Thread(target=reader,daemon=True).start()
        try:
            self.rpc('initialize',dict(clientInfo=dict(name='wuji_eval',title='Wuji Study',version='1.0'),capabilities=dict(experimentalApi=True)))
            self.send({'method':'initialized'})
            r=self.rpc('thread/start',dict(model=MODEL,ephemeral=True,sandbox='read-only',approvalPolicy='never',
               cwd=self.tmp.name,allowProviderModelFallback=False,developerInstructions='You are the robot policy in a blind simulation. Do not call any tools, use files, memory, internet or other agents. Only use observations from this episode. Reply with a single compact JSON object. No surrounding prose.'))
            self.thread=r['thread']['id']
            self.name=r['model']
            if self.name!=MODEL: raise RuntimeError('model mismatch '+self.name)
        except BaseException:
            self.close()
            raise
    def close(self):
        if self.proc.poll() is None:
            self.proc.terminate()
            try:self.proc.wait(4)
            except sp.TimeoutExpired:self.proc.kill()
        self.tmp.cleanup()
    def send(self,d):
        self.proc.stdin.write(json.dumps(d)+'\n')
        self.proc.stdin.flush()
    def next(self):
        d=self.q.get(timeout=180)
        if d is None: raise RuntimeError('app server exited')
        if 'method' in d and 'id' in d:
            self.send(dict(id=d['id'],error=dict(code=-32601,message='not available')))
        return d
    def rpc(self,method,params):
        self.n+=1
        self.send(dict(method=method,params=params,id=self.n))
        while True:
            d=self.next()
            if d.get('id')==self.n and 'method' not in d:
                if 'error' in d:raise RuntimeError(str(d['error'])[:500])
                return d['result']
    def act(self,text,pictures):
        items=[dict(type='text',text=text)]
        for blob in pictures:
            items.append(dict(type='image',url='data:image/jpeg;base64,'+base64.b64encode(blob).decode()))
        r=self.rpc('turn/start',dict(threadId=self.thread,input=items,effort=EFFORT))
        reply=''
        while True:
            d=self.next()
            event=d.get('method')
            p=d.get('params',{})
            if event=='item/completed':
                item=p['item']
                if item['type']=='agentMessage':reply=item['text']
                if item['type'] in ('commandExecution','fileChange','mcpToolCall','webSearch','collabAgentToolCall','imageView'):
                    raise RuntimeError('unexpected tool '+item['type'])
            if event=='turn/completed':
                t=p['turn']
                if t['status']!='completed' or not reply:raise RuntimeError(str(t.get('error'))[:500])
                return reply
if __name__=='__main__':
    m=Model()
    try:
        print(m.name,m.act('测试协议，只返回 {"ok":1}',[]),flush=True)
        print(m.act('测试第二轮，只返回 {"ok":2}',[]))
    finally:m.close()
