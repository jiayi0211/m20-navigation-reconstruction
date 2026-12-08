import argparse
import json
from pathlib import Path
from .simulation import run_navigation, replay_sensors


def main():
    parser=argparse.ArgumentParser(description="M20 evidence-guided offline navigation reconstruction")
    parser.add_argument("--scenario",choices=["baseline","dynamic","loss","realmap","all"],default="baseline")
    parser.add_argument("--output",type=Path,default=Path(__file__).resolve().parents[1]/"results")
    parser.add_argument("--seed",type=int,default=7)
    parser.add_argument("--max-steps",type=int,default=1000)
    parser.add_argument("--replay",type=Path)
    args=parser.parse_args()
    if args.replay:
        print(json.dumps(replay_sensors(args.replay),indent=2));return
    scenarios=["baseline","dynamic","loss","realmap"] if args.scenario=="all" else [args.scenario]
    results=[]
    for scenario in scenarios:
        result=run_navigation(scenario,args.output/scenario,args.seed,args.max_steps)
        print(json.dumps(result,indent=2,ensure_ascii=False),flush=True)
        results.append(result)
    if not all(r["success"] and r["collisions"]==0 for r in results):
        raise SystemExit(1)


if __name__=="__main__":
    main()
