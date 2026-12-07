"""Assemble the replay selector's multimodal messages without network access."""
import argparse
import base64
import json
from pathlib import Path


def messages(root, task):
    context={k:v for k,v in task.items() if k not in ('model_images','map_layout')}
    content=[dict(type='text',text='Use the instruction, views, and reachable action IDs. The final image contains the current-instruction overview on the left and the fixed-scale forward-up local map on the right. A door estimate does not establish traversability.\n'+json.dumps(context,ensure_ascii=False))]
    for name in task['model_images']:
        path=root/name
        content.append(dict(type='text',text=path.stem))
        data=base64.b64encode(path.read_bytes()).decode('ascii')
        content.append(dict(type='image_url',image_url=dict(url='data:image/png;base64,'+data,detail='high')))
    return [dict(role='user',content=content)]


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('inputs',type=Path);p.add_argument('case');p.add_argument('out',type=Path);args=p.parse_args()
    task=json.loads((args.inputs/'tasks.json').read_text())[args.case]
    with args.out.open('x') as f: json.dump(messages(args.inputs,task),f)
