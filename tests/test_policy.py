import unittest
import policy
from station import State

class PolicyTests(unittest.TestCase):
    def test_signed_selection_to_edge_and_expiry(self):
        key=b'x'*32
        now=[1.]
        edge=policy.PolicyRuntime(key,lambda:now[0])
        pi=State('pi',lambda:now[0],key=key)
        pi.measured([0.]*6,[0,0],4)
        def exchange():
            obs=pi.observation()
            status=edge.observe(obs)
            receipt=policy.signed(key,'receipt',{'session':pi.session,'sequence':obs['sequence'],'status':status})
            self.assertTrue(pi.receipt({'schema':'aethr.fr3.edge-receipt.v1','source_session':pi.session,
                                        'source_sequence':obs['sequence'],'policy_report':receipt}))
            return status
        r=exchange()
        self.assertTrue(pi.select_policy(policy.ID,r['epoch'],r['revision']))
        self.assertFalse(pi.select_policy(policy.ID,r['epoch'],r['revision']))
        cmd=pi.selection
        r=exchange()
        self.assertEqual(r['active'],policy.ID)
        self.assertEqual(r['result']['degrees'],0)
        self.assertEqual(exchange()['samples'],1)
        pi.measured([0,1,0,0,0,0],[0,0],3)
        self.assertEqual(exchange()['result']['joint'],2)
        self.assertTrue(pi.select_policy(None,r['epoch'],r['revision']))
        self.assertIsNone(exchange()['active'])
        obs=pi.observation()
        self.assertIsNone(edge.observe({**obs,'policy_command':cmd})['active'])
        r=edge.status()
        new=policy.signed(key,'selection',{'ticket':r['ticket'],'epoch':r['epoch'],'revision':r['revision'],'active':policy.ID,'session':pi.session})
        self.assertIsNone(edge.observe({**obs,'policy_command':{**new,'mac':'bad'}})['active'])
        now[0]+=10
        self.assertIsNone(edge.observe({**obs,'policy_command':new})['active'])

    def test_imported_classifier_prediction_and_invalid_weights(self):
        model={'format':'aethr.joint-classifier.rad.v1','name':'Sign of J1','labels':['minus','plus'],'weights':[1,0,0,0,0,0],'bias':0}
        self.assertTrue(policy.valid_model(model))
        for override in ({'weights':[1]*7},{'bias':float('nan')},{'weights':[True]*6},{'labels':['x','x']},{'script':'pass'}):
            self.assertFalse(policy.valid_model({**model,**override}))
        edge=policy.PolicyRuntime(b'x'*32)
        obs={'session':'test','fresh':True,'position_rad':[-1]*6,'received_at':'first'}
        status=edge.observe(obs)
        cmd={'session':'test','epoch':status['epoch'],'ticket':status['ticket'],'revision':0,
             'active':policy.LINEAR,'model':model}
        status=edge.observe({**obs,'policy_command':policy.signed(edge.key,'selection',cmd)})
        self.assertEqual(status['result'],{'label':'minus','score':-1})
        self.assertEqual(status['model_hash'],policy.model_id(model))
        self.assertIsNone(edge.observe({**obs,'fresh':False})['result'])
        self.assertEqual(edge.observe({**obs,'position_rad':[1]*6,'received_at':'second'})['result']['label'],'plus')
