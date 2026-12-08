// Declarative ability phases. New full-body requests are queued, never replace flight.
export class ActionScheduler{
 constructor(graph){this.graph=graph;this.queue=[];this.current=null;this.events=[];}
 request(name){if(!this.graph.actions[name]||this.queue.length>=4)return false;this.queue.push(name);return true;}
 start(name){const phases=this.graph.actions[name];if(!phases?.length)throw Error('Unsupported ability '+name);this.current={name,index:0,segment:phases[0]};this.events.push({event:'enter',name,phase:phases[0].phase});return this.current;}
 dispatch(ready){if(this.current||!ready||!this.queue.length)return null;return this.start(this.queue.shift());}
 advance(){if(!this.current)return null;const {name,index}=this.current,phases=this.graph.actions[name];if(index+1>=phases.length){this.events.push({event:'complete',name});this.current=null;return null;}this.current={name,index:index+1,segment:phases[index+1]};this.events.push({event:'enter',name,phase:phases[index+1].phase});return this.current;}
 cancelPending(){this.queue=[];}
}
