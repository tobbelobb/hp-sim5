"""Synchronize the Physics Completion GitHub Project from the package registry."""

import argparse
import json
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
TITLE = "Physics Completion"
FIELD = "Physics stage"
STAGES = (
    "Investigation", "Contract established", "Implementation", "Integration",
    "Physical validation", "Maintainer acceptance",
)
SELECT = "id options { id name description color }"


def graphql(query, **variables):
    result = subprocess.run(
        ["gh", "api", "graphql", "--input", "-"], text=True, check=True,
        input=json.dumps({"query": query, "variables": variables}), stdout=subprocess.PIPE,
    )
    return json.loads(result.stdout)["data"]


def mutate(name, fields, **values):
    input_type = name[0].upper() + name[1:] + "Input"
    query = f"mutation($input:{input_type}!) {{ {name}(input:$input) {{ {fields} }} }}"
    return graphql(query, input=values)[name]


def nodes(node_id, node_type, connection, selection, arguments=""):
    """Read the entire connection before deciding whether a resource exists."""
    query = f"""query($id:ID!, $after:String) {{ node(id:$id) {{ ... on {node_type} {{
        rows: {connection}(first:100, after:$after {arguments}) {{
            pageInfo {{ hasNextPage endCursor }} nodes {{ {selection} }}
        }}
    }} }} }}"""
    cursor = None
    while True:
        page = graphql(query, id=node_id, after=cursor)["node"]["rows"]
        yield from page["nodes"]
        if not page["pageInfo"]["hasNextPage"]:
            return
        cursor = page["pageInfo"]["endCursor"]


def sync(repo, number):
    owner, name = repo.split("/")
    packages = json.loads((ROOT / "physics/status.json").read_text())["packages"]
    stages = {}
    for package in packages:
        issue, stage = package["parent_issue"], package["stage"]
        if type(issue) is not int or issue <= 0 or stage not in STAGES or issue in stages:
            raise ValueError(f"Invalid issue/stage assignment in {package['id']}")
        stages[issue] = stage
    # Resolve issue identities before writing anything, including project creation.
    selections = " ".join(f"i{i}:issue(number:{i}) {{ id }}" for i in stages)
    repository = graphql(
        f"""query($owner:String!, $name:String!) {{ repository(owner:$owner,name:$name) {{
            id owner {{ id }} {selections}
        }} }}""", owner=owner, name=name,
    )["repository"]
    issues = {}
    for i, stage in stages.items():
        issue = repository[f"i{i}"]
        if not issue:
            raise ValueError(f"Issue {repo}#{i} was not found")
        issues[issue["id"]] = (i, stage)
    owner_id = repository["owner"]["id"]
    projects = [
        p for p in nodes(owner_id, "ProjectV2Owner", "projectsV2", "id title number closed url")
        if p["title"] == TITLE and (number is None or number == p["number"])
    ]
    if len(projects) > 1:
        raise ValueError("Multiple matching projects. Select the intended --project-number.")
    if not projects:
        if number is not None:
            raise ValueError(f"No {TITLE} project with number {number} under {owner}")
        project = mutate("createProjectV2", "projectV2 {id url}", ownerId=owner_id,
                         repositoryId=repository["id"], title=TITLE)["projectV2"]
    else:
        project = projects[0]
        if project["closed"]:
            raise ValueError(f"The selected project is closed: {project['url']}")
        if repository["id"] not in {r["id"] for r in nodes(project["id"], "ProjectV2", "repositories", "id")}:
            mutate("linkProjectV2ToRepository", "repository {id}", projectId=project["id"],
                   repositoryId=repository["id"])
    pid = project["id"]
    field = graphql(f"""query($id:ID!, $name:String!) {{ node(id:$id) {{ ... on ProjectV2 {{
        field(name:$name) {{ __typename ... on ProjectV2SingleSelectField {{ {SELECT} }} }}
    }} }} }}""", id=pid, name=FIELD)["node"]["field"]
    if field and field["__typename"] != "ProjectV2SingleSelectField":
        raise ValueError(f"{FIELD} exists with incompatible type {field['__typename']}")
    options = list(field["options"]) if field else []
    existing = {opt["name"] for opt in options}
    missing = [{"name": s, "description": "", "color": "GRAY"} for s in STAGES if s not in existing]
    if not field:
        field = mutate("createProjectV2Field", f"projectV2Field {{ ... on ProjectV2SingleSelectField {{ {SELECT} }} }}",
                       projectId=pid, name=FIELD, dataType="SINGLE_SELECT",
                       singleSelectOptions=missing)["projectV2Field"]
    elif missing:
        # Keep each existing option's ID so assigned values survive an option update.
        field = mutate("updateProjectV2Field", f"projectV2Field {{ ... on ProjectV2SingleSelectField {{ {SELECT} }} }}",
                       fieldId=field["id"], singleSelectOptions=options + missing)["projectV2Field"]
    option_ids = {o["name"]: o["id"] for o in field["options"]}
    items = {
        row["content"]["id"]: row
        for row in nodes(pid, "ProjectV2", "items", f"""id isArchived content {{ ... on Issue {{ id }} }}
            stage:fieldValueByName(name:"{FIELD}") {{ ... on ProjectV2ItemFieldSingleSelectValue {{ optionId }} }}""",
                         ", archivedStates:[ARCHIVED,NOT_ARCHIVED]")
        if row.get("content") and "id" in row["content"]
    }
    for issue_id, (issue_number, stage) in issues.items():
        item = items.get(issue_id)
        if item and (item["stage"] or {}).get("optionId") == option_ids[stage]:
            continue
        if not item:
            item = mutate("addProjectV2ItemById", "item {id}", projectId=pid, contentId=issue_id)["item"]
        mutate("updateProjectV2ItemFieldValue", "projectV2Item {id}", projectId=pid,
               itemId=item["id"], fieldId=field["id"], value={"singleSelectOptionId": option_ids[stage]})
        print(f"#{issue_number} → {stage}")
    print(project["url"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", default="tobbelobb/hp-sim5", help="GitHub OWNER/REPO")
    parser.add_argument("--project-number", type=int, help="Select an existing project of the same title")
    args = parser.parse_args()
    try:
        sync(args.repo, args.project_number)
    except (ValueError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))


if __name__ == "__main__":
    main()
