"""Local source inventory; unknown physical fields stay unknown."""
import hashlib,json,math
from pathlib import Path
import yaml
from .jobs import atomic_json

class ResourceRegistry:
    def __init__(self, paths, workspace=None): self.paths=paths; self.workspace=Path(workspace) if workspace else None
    @classmethod
    def from_config(cls,path): return cls(yaml.safe_load(Path(path).read_text()))
    def cloth_inventory(self):
        result=[]
        if not self.workspace:return result
        manifests = [p for folder in ('cloth_assets','native_surface_assets','fluid_assets')
                     for p in (self.workspace/folder).glob('*/manifest.json')]
        for manifest_path in sorted(manifests):
            cloth=json.loads(manifest_path.read_text())
            validation_path=self.workspace/'cloth_validation'/(cloth['content_hash']+'.json')
            validation=json.loads(validation_path.read_text()) if validation_path.exists() else None
            verified=all((manifest_path.parent/f).is_file() and hashlib.sha256((manifest_path.parent/f).read_bytes()).hexdigest()==h for f,h in cloth['file_hashes'].items())
            kind=cloth.get('asset_kind','cloth')
            result.append({'id':kind+':'+cloth['content_hash'],'provider':kind,'asset_kind':kind,
                'label':cloth['name'],'source':str(manifest_path),'source_available':verified,
                'source_hash':cloth['content_hash'],'dimensions_m':cloth['dimensions_m'],
                'mass_kg':cloth['physics'].get('mass_kg'),'joints':[],'operations':[],
                'provenance':cloth['source'],'metadata':cloth,'physics_validation':validation,
                'verification_scope':'Geometry and dependency hashes; per-task physics evidence is separate'})
        result.sort(key=lambda x:bool(x.get('physics_validation') and x['physics_validation'].get('acceptance_status')=='passed_fixture_scope'),reverse=True)
        return result
    def packaged_inventory(self):
        library = self.paths.get('asset_library')
        if not library:
            return []
        root = Path(library).resolve()
        index = root/'resource_inventory.json'
        if not index.is_file():
            return []
        rows = json.loads(index.read_text())
        for row in rows:
            source = (root/row['source']).resolve()
            if not source.is_relative_to(root):
                raise ValueError('Library source escapes its root')
            row['source'] = str(source)
            row['source_available'] = source.is_file()
            row['manifest_hash_matches'] = source.is_file() and hashlib.sha256(source.read_bytes()).hexdigest() == row['source_hash']
        return [row for row in rows if row['source_available'] and row['manifest_hash_matches']]

    def inventory(self):
        packaged = self.packaged_inventory()
        root=Path(self.paths.get('artisan', '.'))
        manifest_path=root/'results/accepted_robot_assets.json'
        manifest=json.loads(manifest_path.read_text()) if not packaged and manifest_path.is_file() else {'assets':[]}
        result=list(packaged)
        for asset in manifest['assets']:
            path=root/asset['mjcf']; actual=hashlib.sha256(path.read_bytes()).hexdigest()
            result.append({'id':'artisan:'+asset['id'],'provider':'artisan','source':str(path),
               'source_hash':actual,'manifest_hash_matches':actual==asset.get('mjcf_sha256'),
               'joints':asset['joints'],'operations':asset.get('operations',[]),
               'dimensions_m':None,'cavity':None,'support_surfaces':None,
               'unknown_fields':['dimensions_m','cavity','support_surfaces'],
               'provenance':asset,'verification_scope':'historical component evidence; new task requires consumer checks'})
        robo=Path(self.paths.get('robolab', '.'))
        # Catalog artifacts are indexed with source identity, never promoted to physical verification.
        catalog=robo/'assets/objects/object_catalog.json'
        if catalog.exists() and not packaged:
            catalog_hash=hashlib.sha256(catalog.read_bytes()).hexdigest()
            for entry in json.loads(catalog.read_text()):
                source=robo/entry['usd_path']
                result.append({'id':'robolab:'+entry['name'], 'provider':'robolab',
                    'source':str(source),'source_available':source.is_file(),
                    'catalog_hash':catalog_hash,
                    'dimensions_m':entry.get('dims'),'mass_kg':entry.get('mass'),
                    'verification_scope':'catalog only; joint and cavity metadata unknown','metadata':entry})
        # Fixtures are furniture too; the object catalog deliberately omits them.
        # Multiple encodings of one source fixture are one indexed object.
        fixtures=robo/'assets/fixtures'
        labels={'table_oak':'长方形桌子（橡木外观）','table_maple':'长方形桌子（枫木外观）',
                'table_bamboo':'长方形桌子（竹材外观）','table_black':'黑色桌子',
                'franka_table':'机器人安装台','grey_bin':'灰色收纳托盘','stand':'支架'}
        seen_fixtures=set()
        for source in ([] if packaged else sorted(fixtures.glob('*.usd*'))):
            if source.stem in seen_fixtures:continue
            seen_fixtures.add(source.stem)
            result.append({'id':'robolab:fixture:'+source.stem,'provider':'robolab','category':'furniture',
                'label':labels.get(source.stem,'家具 · '+source.stem),'source':str(source),
                'source_available':True,'source_hash':hashlib.sha256(source.read_bytes()).hexdigest(),
                'dimensions_m':None,'mass_kg':None,'support_surfaces':None,
                'unknown_fields':['dimensions_m','mass_kg','support_surfaces','asset_license'],
                'provenance':{'repository':'https://github.com/NVlabs/RoboLab','relative_path':str(source.relative_to(robo)),
                              'license':'unknown; repository code license is not proof of individual asset rights'},
                'verification_scope':'Local USD present and hashed; composition units/collision/physical checks still required'})
        result.extend(self.cloth_inventory())
        if self.workspace and (self.workspace/'jobs.sqlite3').exists():
            from .store import ProjectStore
            import xml.etree.ElementTree as ET
            store=ProjectStore(self.workspace);seen=set()
            with store.jobs.db() as db:projects=[r[0] for r in db.execute('SELECT DISTINCT project FROM snapshots')]
            for project in projects:
                snapshot=store.get(project)
                for entry in snapshot['artifacts'].values():
                    if entry['type']!='AssetBundle' or entry.get('freshness')=='stale':continue
                    content=store.read_blob(entry['content_hash']);asset=content.get('runtime_asset')
                    if not asset or asset.get('format')=='native_cloth' or 'source_exports' not in asset:continue
                    source=Path(asset['source_exports'])/'object.urdf'
                    if not source.exists():continue
                    h=hashlib.sha256(source.read_bytes()).hexdigest()
                    identity=(asset['candidate_id'],h)
                    if identity in seen:continue
                    seen.add(identity)
                    operations_file=source.parent/'manipulation.json'
                    conversion_file=Path(asset['usd_dir'])/'conversion.json'
                    conversion=json.loads(conversion_file.read_text()) if conversion_file.exists() else {}
                    verified=h==asset['source_urdf_sha256'] and conversion.get('source_hashes',{}).get('object.urdf')==h and conversion.get('pass') is True
                    dims=[b-a for a,b in zip(conversion['bbox_min_m'],conversion['bbox_max_m'])] if verified and 'bbox_min_m' in conversion else None
                    result.append({'id':'generated:'+asset['asset_id']+':'+asset['candidate_id'][:12], 'provider':'artisan','source':str(source),'source_hash':h,
                        'manifest_hash_matches':verified,'joints':[{'name':j.attrib['name'],'type':j.attrib['type']} for j in ET.parse(source).getroot().findall('joint')],
                        'operations':json.loads(operations_file.read_text()).get('operations',[]) if operations_file.exists() else [],
                        'dimensions_m':dims,'dimensions_source':'converted USD rest-pose AABB including handle, not nominal cabinet dimensions',
                        'cavity':None,'support_surfaces':None,'unknown_fields':['cavity','support_surfaces'],
                        'provenance':{'project':project,'revision':snapshot['revision'],'artifact':entry,'candidate_id':asset['candidate_id']},
                        'verification_scope':'Exact locally generated source/conversion identity; old task evidence does not validate a new task.'})
        return result
    def search(self,query):
        allowed={'joint_types','operation_intents','dimensions_m_min','dimensions_m_max','requires_cavity','requires_support_surface','providers','asset_ids'}
        if set(query)-allowed:raise ValueError('Unsupported resource-query constraints: '+','.join(sorted(set(query)-allowed)))
        for bound in ('dimensions_m_min','dimensions_m_max'):
            if bound in query and (len(query[bound])!=3 or any(type(x) not in (float,int) or not math.isfinite(x) or x<0 for x in query[bound])):raise ValueError('Dimensions require three nonnegative metres')
        rows=self.cloth_inventory() if set(query.get('providers',[]))=={'cloth'} else self.inventory(); result=[]
        for row in rows:
            if query.get('providers') and row['provider'] not in query['providers']:continue
            if query.get('asset_ids') and row['id'] not in query['asset_ids']:continue
            if query.get('requires_cavity') and row.get('cavity') is not True:continue
            if query.get('requires_support_surface') and not row.get('support_surfaces'):continue
            dims=row.get('dimensions_m')
            if any(k in query for k in ('dimensions_m_min','dimensions_m_max')) and dims is None:continue
            if 'dimensions_m_min' in query and any(x<y for x,y in zip(dims,query['dimensions_m_min'])):continue
            if 'dimensions_m_max' in query and any(x>y for x,y in zip(dims,query['dimensions_m_max'])):continue
            kinds=query.get('joint_types',[])
            operations=query.get('operation_intents',[])
            actual={j.get('type',j.get('category','')) for j in row.get('joints',[])}
            op={j.get('task_intent','') for j in row.get('operations',[])}
            if kinds and not actual.intersection(kinds): continue
            if operations and not op.intersection(operations): continue
            result.append(row)
        return {'query':query,'matches':result,'unknown_fields_policy':'unknown does not satisfy a hard constraint'}
