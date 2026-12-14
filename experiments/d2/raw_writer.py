"""Bounded pixel recorder kept off the control/ingress thread."""
import queue,threading,traceback,json
from pathlib import Path
import numpy as np

class RawWriter:
    def __init__(self,root,capacity=8):
        self.root=Path(root);self.queue=queue.Queue(capacity);self.counts={'enqueued':0,'written':0,'dropped_queue_full':0};self.error=None
        self.thread=threading.Thread(target=self.run,name='raw-pixel-writer',daemon=True);self.thread.start()
    def submit(self,name,arrays):
        if self.error:raise RuntimeError('raw recorder failed: '+self.error)
        try:self.queue.put_nowait((name,arrays));self.counts['enqueued']+=1;return True
        except queue.Full:self.counts['dropped_queue_full']+=1;return False
    def run(self):
        while True:
            item=self.queue.get()
            try:
                if item is None:return
                name,arrays=item;np.savez(self.root/name,**arrays);self.counts['written']+=1
            except BaseException:self.error=traceback.format_exc()
            finally:self.queue.task_done()
    def close(self):
        self.queue.put(None);self.queue.join();self.thread.join()
        (self.root/'raw_writer.json').write_text(json.dumps({**self.counts,'error':self.error,'compression':'none online; archive offline'},indent=2)+'\n')
        if self.error:raise RuntimeError(self.error)
